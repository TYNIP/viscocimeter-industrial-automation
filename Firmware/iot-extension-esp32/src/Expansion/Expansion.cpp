#include "Expansion.h"
#include "ClassificationServo.h"

#include <cstring>
#include "SimpleGPIO.h"
#include "config/definitions.h"
#include "config/settings.h"
#include "esp_log.h"

namespace {
using namespace extension;
constexpr char tag[] = "Expansion";
constexpr gpio_num_t inputs[] = {RIGHT_EMPTY_PIN, LEFT_EMPTY_PIN,
    NEMA_NEXT_PIN, EMERGENCY_STOP_PIN, EMERGENCY_RESUME_PIN, RESET_INITIAL_PIN};
constexpr gpio_num_t outputs[] = {RIGHT_REQUEST_PIN, LEFT_REQUEST_PIN, INITIAL_READY_PIN, FAN_PIN, PUMP_PIN,
    MEASUREMENT_DONE_PIN, STORAGE_HIGH_FULL_PIN, STORAGE_MEDIUM_FULL_PIN, STORAGE_WASTE_FULL_PIN};
constexpr unsigned emergency = unsigned(Input::EmergencyStop);
constexpr unsigned pump = unsigned(Output::Pump);
constexpr unsigned next = unsigned(Input::NemaNext);
constexpr unsigned done = unsigned(Output::MeasurementDone);
constexpr unsigned leftPin = unsigned(Output::LeftRequest), rightPin = unsigned(Output::RightRequest);
constexpr unsigned stoppedIndex = outputCount;
constexpr unsigned classificationIndex = outputCount + 1;

constexpr bool requestInput(unsigned i)
{
    return i >= unsigned(Input::NemaNext) && i != emergency;
}

constexpr bool validPins()
{
    uint64_t used = (1ULL << 0) | (1ULL << 1) | (1ULL << 3) | (1ULL << 12) |
                    (0x3FULL << 6) | (1ULL << 22); // GPIO22 stays unused.
    const auto reserve = [&used](gpio_num_t pin, int limit) {
        if (pin < 0 || pin >= limit || (used & (1ULL << pin))) return false;
        used |= 1ULL << pin;
        return true;
    };
    for (auto pin : inputs) if (!reserve(pin, 40)) return false;
    for (auto pin : outputs) if (!reserve(pin, 34)) return false;
    return reserve(SERVO_1_PIN, 34) && reserve(SERVO_2_PIN, 34);
}
static_assert(validPins() && sizeof(inputs) / sizeof(*inputs) == inputCount &&
              sizeof(outputs) / sizeof(*outputs) == outputCount && inputCount + outputCount == 15);

SimpleGPIO inputGpio[inputCount], outputGpio[outputCount];
struct InputState { int raw{-1}, stable{-1}; int64_t changedAt{}; bool riseArmed{}; };
InputState levels[inputCount];
int outputLevels[outputCount];
bool ready{}, stopped{true}, emergencyLatched{}, emergencySent{}, resumeQualified{};
int64_t pumpEnds{}, nextSnapshot{}, stationExpires{}, requestEnds{};
unsigned heldOutput{};
bool autoOwner{};
int64_t autoFeedEnds{};
unsigned autoFeedPin{};
uint32_t openGrant{}, highGrant{}, closeGrant{}, levelCause{}, eventCause{};
uint32_t doseId{}, completedDose{};
bool servoStopFailed{};
uint32_t changedInputs{}, changedOutputs{}, events{};
unsigned cursor{};

bool set(unsigned i, bool high)
{
    auto& gpio = outputGpio[i];
    if (!gpio.set(high) || gpio.get() != int(high)) {
        outputLevels[i] = -1;
        return false;
    }
    if (outputLevels[i] != int(high)) {
        outputLevels[i] = int(high);
        changedOutputs |= 1u << i;
        ESP_LOGI(tag, "%s GPIO%d %s", outputNames[i], int(outputs[i]), high ? "HIGH" : "LOW");
    }
    return true;
}

void sampleStop()
{
    if (inputGpio[emergency].get() == 1 && (!emergencyLatched || resumeQualified)) {
        resumeQualified = false;
        levels[unsigned(Input::EmergencyResume)].riseArmed = false;
        emergencyLatched = true;
        emergencySent = false;
        Expansion::stop();
    }
}

ResultCode denied([[maybe_unused]] const char* name, [[maybe_unused]] const char* reason)
{
    ESP_LOGW(tag, "%s denied: %s", name, reason);
    return ResultCode::Denied;
}

ResultCode write(unsigned i, bool high)
{
    const bool unchanged = outputLevels[i] == int(high);
    if (!set(i, high)) {
        ESP_LOGE(tag, "%s GPIO%d failed readback", outputNames[i], int(outputs[i]));
        Expansion::stop();
        return ResultCode::GpioError;
    }
    if (unchanged) {
        changedOutputs |= 1u << i;
        ESP_LOGI(tag, "%s GPIO%d %s", outputNames[i], int(outputs[i]), high ? "HIGH" : "LOW");
    }
    return ResultCode::Ok;
}

ResultCode startPump(uint32_t id)
{
    if (!ready || stopped || pumpEnds || (id && outputGpio[pump].get() != 0))
        return denied("PUMP_START", "pump unavailable or active");
    if (write(pump, true) != ResultCode::Ok) return ResultCode::GpioError;
    doseId = id;
    completedDose = 0;
    pumpEnds = esp_timer_get_time() + PUMP_TIME_MS * 1000LL;
    return ResultCode::Ok;
}

ResultCode expireRequest(int64_t now)
{
    if (!requestEnds || now < requestEnds) return ResultCode::Ok;
    requestEnds = 0;
    return write(heldOutput, false);
}
}

void Expansion::setup()
{
    ready = true;
    for (unsigned i = 0; i < outputCount; ++i) {
        const bool ok = outputGpio[i].setup(outputs[i], GPIO_MODE_INPUT_OUTPUT);
        ready &= ok;
        outputLevels[i] = ok ? outputGpio[i].get() : -1;
    }
    for (unsigned i = 0; i < inputCount; ++i)
        ready &= inputGpio[i].setup(inputs[i], GPIO_MODE_INPUT);
    ClassificationServo::setup(SERVO_CALIBRATION, SERVO_HIGH, SERVO_LOW, SERVO_WASTE);
    ready &= stop();
    if (!ready) ESP_LOGE(tag, "GPIO initialization failed; outputs inhibited");
    snapshot();
}

bool Expansion::stop()
{
    stopped = true;
    pumpEnds = requestEnds = autoFeedEnds = 0;
    doseId = completedDose = 0;
    autoOwner = false;
    openGrant = highGrant = closeGrant = levelCause = eventCause = 0;
    if (events & (1u << next)) ESP_LOGW(tag, "NEMA_NEXT discarded before TX by STOP or session fence");
    events = 0;
    servoStopFailed = !ClassificationServo::disable();
    bool ok = !servoStopFailed;
    for (unsigned i = 0; i < outputCount; ++i) ok &= set(i, false);
    changedOutputs = (1u << (classificationIndex + 1)) - 1;

    // Reject a HIGH already present at the session fence, even before it qualifies.
    for (unsigned i = 0; i < inputCount; ++i)
        if (requestInput(i) && !(emergencyLatched && i == unsigned(Input::EmergencyResume)) &&
            inputGpio[i].get() != 0) levels[i].riseArmed = false;
    return ok;
}

bool Expansion::outputsStopped() { return stopped; }

void Expansion::snapshot()
{
    changedInputs = (1u << inputCount) - 1;
    changedOutputs = (1u << (classificationIndex + 1)) - 1;
    emergencySent = false;
    if (emergencyLatched && resumeQualified) events |= 1u << unsigned(Input::EmergencyResume);
    nextSnapshot = esp_timer_get_time() + IOT_SNAPSHOT_US;
}

void Expansion::update()
{
    const auto now = esp_timer_get_time();
    sampleStop();
    expireRequest(now);
    if (autoFeedEnds && now >= autoFeedEnds) {
        ESP_LOGW(tag, "Automatic feed expired; transfer uncertain");
        stop();
    }
    for (unsigned i = 0; i < inputCount; ++i) {
        auto& state = levels[i];
        int raw = inputGpio[i].get();
        if (raw != state.raw) {
            state.raw = raw;
            state.changedAt = now;
        }
        const bool qualified = now - state.changedAt >= INPUT_QUALIFY_MS * 1000LL;
        if (requestInput(i) && raw == 0 && qualified) state.riseArmed = true;
        if (state.stable != raw && (raw < 0 || (i == emergency && raw == 1) || qualified)) {
            if (i == next) {
                if (raw == 1) {
                    levelCause = eventCause = highGrant = openGrant;
                    openGrant = 0; // Each opening can authorize only one rising edge.
                } else {
                    levelCause = raw == 0 ? closeGrant : 0;
                    highGrant = closeGrant = openGrant = 0;
                }
            }
            const bool rising = state.stable == 0 && raw == 1 && state.riseArmed;
            if (i == next && raw == 1) {
                if (!rising) ESP_LOGW(tag, "NEMA_NEXT HIGH without a qualified LOW baseline");
                else if (stopped) ESP_LOGW(tag, "NEMA_NEXT rising edge blocked: IoT stopped");
                else {
                    events |= 1u << i;
                    stationExpires = now + NEMA_NEXT_LIFETIME_US;
                    ESP_LOGI(tag, "NEMA_NEXT rising edge generated an event");
                }
            } else if (rising) {
                if (i == unsigned(Input::EmergencyResume) && emergencyLatched) {
                    if (levels[emergency].stable != 0 || inputGpio[emergency].get() != 0) {
                        ESP_LOGW(tag, "RESUME ignored: emergency input active");
                        state.stable = raw;
                        changedInputs |= 1u << i;
                        continue;
                    }
                    resumeQualified = true;
                    ESP_LOGI(tag, "RESUME qualified; outputs remain stopped");
                }
                events |= 1u << i;
            }
            state.stable = raw;
            changedInputs |= 1u << i;

            ESP_LOGI(tag, "%s GPIO%d %s", inputNames[i], int(inputs[i]),
                     raw < 0 ? "UNKNOWN" : raw ? "HIGH" : "LOW");
        }
    }

    if (stopped) {
        if (servoStopFailed) servoStopFailed = !ClassificationServo::disable();
        for (unsigned i = 0; i < outputCount; ++i)
            if (outputGpio[i].get() == 1) set(i, false);
    } else if (doseId && outputGpio[pump].get() != 1) {
        ESP_LOGE(tag, "Automatic PUMP lost HIGH before timed shutdown");
        stop();
    } else if (pumpEnds && now >= pumpEnds) {
        pumpEnds = 0;
        if (write(pump, false) == ResultCode::Ok) {
            completedDose = doseId;
            ESP_LOGI(tag, "PUMP timer completed");
        }
        doseId = 0;
    }
    if (now >= nextSnapshot) snapshot();
}

int Expansion::input(Input signal)
{
    const auto i = unsigned(signal);
    return i < inputCount ? levels[i].stable : -1;
}

int Expansion::output(Output signal)
{
    const auto i = unsigned(signal);
    return i < outputCount ? outputGpio[i].get() : -1;
}

ResultCode Expansion::request(bool left, bool renewal, int64_t expiresAt)
{
    sampleStop();
    const auto now = esp_timer_get_time();
    if (expireRequest(now) != ResultCode::Ok) return ResultCode::GpioError;
    if (autoOwner || !ready || stopped || expiresAt <= now || expiresAt - now > IOT_REQUEST_LEASE_US)
        return ResultCode::Denied;

    const unsigned pin = unsigned(left ? Output::LeftRequest : Output::RightRequest);
    const unsigned other = unsigned(left ? Output::RightRequest : Output::LeftRequest);
    if (outputGpio[other].get() != 0) return ResultCode::Denied;
    if (renewal) {
        if (!requestEnds || heldOutput != pin || outputGpio[pin].get() != 1) return ResultCode::Denied;
    } else {
        if (requestEnds || outputGpio[pin].get() != 0) return ResultCode::Denied;
        if (write(pin, true) != ResultCode::Ok) return ResultCode::GpioError;
        heldOutput = pin;
    }
    requestEnds = expiresAt;
    return ResultCode::Ok;
}

ResultCode Expansion::automatic(AutoCommand cmd, uint32_t id, uint32_t maxHoldMs)
{
    sampleStop();
    const int64_t now = esp_timer_get_time();
    if (autoFeedEnds && now >= autoFeedEnds) stop();
    if (!ready || stopped || !id || requestEnds) return ResultCode::Denied;
    const bool prime = cmd == AutoCommand::PrimeLeft || cmd == AutoCommand::PrimeRight;
    if (!prime && !autoOwner) return ResultCode::Denied;
    if (cmd == AutoCommand::Pump) return startPump(id);

    // Read the pad again at the output write. An old edge still being debounced
    // must not acquire the identity of a later opening or closure command.
    const auto stableNext = [&](int expected) {
        return levels[next].stable == expected && levels[next].raw == expected &&
               inputGpio[next].get() == expected && now - levels[next].changedAt >= INPUT_QUALIFY_MS * 1000LL;
    };
    if (startsFeed(cmd)) {
        if (!maxHoldMs || autoFeedEnds || openGrant || highGrant || closeGrant ||
            !stableNext(0) || outputGpio[done].get() != 0 ||
            outputGpio[leftPin].get() != 0 || outputGpio[rightPin].get() != 0)
            return ResultCode::Denied;
        const bool left = cmd == AutoCommand::PrimeLeft || cmd == AutoCommand::FeedLeft;
        const unsigned empty = unsigned(left ? Input::LeftEmpty : Input::RightEmpty);
        if (levels[empty].stable != 0 || inputGpio[empty].get() != 0) return ResultCode::Denied;
        const auto pin = left ? leftPin : rightPin;
        const auto result = write(pin, true);
        if (result == ResultCode::Ok) {
            autoOwner = true;
            autoFeedPin = pin;
            autoFeedEnds = now + int64_t(maxHoldMs) * 1000;
            openGrant = prime ? id : 0;
            levelCause = 0;
        }
        return result;
    }
    if (cmd == AutoCommand::DoneOn) {
        if (openGrant || highGrant || closeGrant || !stableNext(0) || outputGpio[done].get() != 0)
            return ResultCode::Denied;
        const auto result = write(done, true);
        if (result == ResultCode::Ok) { openGrant = id; levelCause = 0; }
        return result;
    }
    if (!highGrant || closeGrant || !stableNext(1)) return ResultCode::Denied;
    if (cmd == AutoCommand::FeedOff && autoFeedEnds) {
        const auto result = write(autoFeedPin, false);
        if (result == ResultCode::Ok) {
            autoFeedEnds = 0;
            if (outputGpio[done].get() == 0) closeGrant = id; // Initial transfer.
        }
        return result;
    }
    if (cmd == AutoCommand::DoneOff && !autoFeedEnds && outputGpio[done].get() == 1) {
        const auto result = write(done, false);
        if (result == ResultCode::Ok) closeGrant = id;
        return result;
    }
    return ResultCode::Denied;
}

ResultCode Expansion::command(const char* name)
{
    sampleStop();
    if (!std::strcmp(name, "STOP")) return stop() ? ResultCode::Ok : ResultCode::GpioError;
    if (!std::strcmp(name, "CLEAR_STOP")) {
        if (!ready) return denied(name, "GPIO initialization failed");
        if (levels[emergency].stable != 0 || inputGpio[emergency].get() != 0)
            return denied(name, "emergency input is not confirmed LOW");
        if (emergencyLatched && !resumeQualified) return denied(name, "waiting for qualified EMERGENCY_RESUME");
        if (!stop()) return ResultCode::GpioError;
        stopped = emergencyLatched = resumeQualified = false;
        events = 0;
        return ResultCode::Ok;
    }

    if (!std::strcmp(name, "PUMP_START")) return startPump(0);
    if (!std::strcmp(name, "PUMP_STOP")) {
        pumpEnds = 0;
        doseId = completedDose = 0;
        return write(pump, false);
    }

    Classification category;
    if (parseClassification(name, category)) {
        if (category == Classification::None || category == Classification::Unknown) return ResultCode::Unsupported;
        if (!ready || stopped) return denied(name, "outputs stopped or unavailable");
        const auto result = ClassificationServo::apply(category);
        if (result == ResultCode::GpioError) stop();
        if (result == ResultCode::Ok) changedOutputs |= 1u << classificationIndex;
        return result;
    }

    Output output;
    bool high;
    if (parseOutputCommand(name, output, high)) {
        if (high && (!ready || stopped)) return denied(name, "outputs stopped or unavailable");
        if (autoOwner && (output == Output::LeftRequest || output == Output::RightRequest ||
                          output == Output::MeasurementDone)) return ResultCode::Denied;
        if (output == Output::LeftRequest || output == Output::RightRequest) {
            if (high) return denied(name, "fresh touch evidence required");
            if (heldOutput == unsigned(output)) requestEnds = 0;
        }
        return write(unsigned(output), high);
    }
    ESP_LOGW(tag, "%s unsupported", name);
    return ResultCode::Unsupported;
}

bool Expansion::report(Kind& kind, const char*& name, bool& high, bool priorityOnly, int64_t* expiresAt, uint32_t* cause)
{
    if (cause) *cause = 0;
    if (expiresAt) *expiresAt = 0;
    if (emergencyLatched && !emergencySent) {
        emergencySent = true;
        kind = Kind::InputEvent;
        name = inputNames[emergency];
        high = true;
        return true;
    }
    if (priorityOnly) return false;
    for (unsigned i = 0; i < inputCount; ++i) {
        if (!(events & (1u << i))) continue;
        events &= ~(1u << i);
        if (i == next) {
            if (esp_timer_get_time() >= stationExpires) {
                ESP_LOGW(tag, "NEMA_NEXT expired before TX queue");
                continue;
            }
            if (expiresAt) *expiresAt = stationExpires;
            if (cause) *cause = eventCause;
        }
        kind = Kind::InputEvent;
        name = inputNames[i];
        high = true;
        return true;
    }
    constexpr unsigned count = inputCount + classificationIndex + 1;
    for (unsigned n = 0; n < count; ++n) {
        const unsigned i = cursor;
        cursor = (cursor + 1) % count;
        int level;
        if (i < inputCount) {
            if (!(changedInputs & (1u << i))) continue;
            changedInputs &= ~(1u << i);
            kind = Kind::Input;
            name = inputNames[i];
            level = input(Input(i));
            if (cause && i == next) *cause = levelCause;
        } else {
            const unsigned j = i - inputCount;
            if (!(changedOutputs & (1u << j))) continue;
            changedOutputs &= ~(1u << j);
            kind = Kind::Output;
            if (j == classificationIndex) {
                name = classificationName(ClassificationServo::applied());
                level = 1;
            } else if (j == stoppedIndex) {
                name = "STOPPED";
                level = int(stopped);
            } else {
                name = outputNames[j];
                level = output(Output(j));
                if (cause && j == pump && level == 0) *cause = completedDose;
            }
        }
        if (level < 0) continue;
        high = level == 1;
        return true;
    }
    return false;
}
