#include "Communication.h"

#include "SimpleBluetooth.h"
#include "esp_timer.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace Communication {
namespace {

constexpr int64_t TELEMETRY_INTERVAL_US = 500000;
constexpr bool MOTOR_HAS_HARDWARE[] = {true, false, false};

enum class Admission { LEGACY, TRANSACTION, MOTOR_OFF };

struct CommandSpec {
    const char* name;
    Command action;
    Admission admission;
};

constexpr CommandSpec COMMANDS[] = {
    {"OFF",         Command::OFF, Admission::LEGACY},
    {"CALIBRATION", Command::CALIBRATE, Admission::LEGACY},
    {"MEASURING",   Command::MEASURE1, Admission::LEGACY},
    {"WASHING",     Command::WASHING, Admission::LEGACY},
    {"CALIBRATE",   Command::CALIBRATE, Admission::TRANSACTION},
    {"MEASURE1",    Command::MEASURE1, Admission::TRANSACTION},
    {"MEASURE2",    Command::MEASURE2, Admission::TRANSACTION},
    {"MEASURE3",    Command::MEASURE3, Admission::TRANSACTION},
    {"MOTOR1ON",    Command::MOTOR1ON, Admission::TRANSACTION},
    {"MOTOR1OFF",   Command::MOTOR1OFF, Admission::MOTOR_OFF},
    {"MOTOR2ON",    Command::MOTOR2ON, Admission::TRANSACTION},
    {"MOTOR2OFF",   Command::MOTOR2OFF, Admission::MOTOR_OFF},
    {"MOTOR3ON",    Command::MOTOR3ON, Admission::TRANSACTION},
    {"MOTOR3OFF",   Command::MOTOR3OFF, Admission::MOTOR_OFF},
};

struct Request {
    const CommandSpec* spec = nullptr;
    uint32_t transaction = 0;
};

SimpleBluetooth bluetooth;
Request active;
uint32_t session = 0;
uint32_t lastTransaction = 0;
int64_t telemetryAt = 0;
bool dirty = true;
bool communicationFailed = false;
bool offAcknowledged = false;

Request parse(const char* text)
{
    if (!std::strncmp(text, "EVENT=", 6)) text += 6;
    else if (!std::strncmp(text, "CMD=", 4)) text += 4;

    char name[16];
    uint64_t transaction = 0;
    if (const char* comma = std::strchr(text, ',')) {
        const auto length = size_t(comma - text);
        if (!length || length >= sizeof(name) || comma[1] < '1' || comma[1] > '9')
            return {};
        for (const char* digit = comma + 1; *digit; ++digit) {
            if (*digit < '0' || *digit > '9') return {};
            transaction = transaction * 10 + unsigned(*digit - '0');
            if (transaction > UINT32_MAX) return {};
        }
        std::memcpy(name, text, length);
        name[length] = '\0';
        text = name;
    }

    for (const auto& spec : COMMANDS) {
        if (transaction && spec.admission == Admission::LEGACY) continue;
        if (!std::strcmp(text, spec.name)) return {&spec, uint32_t(transaction)};
    }
    return {};
}

bool readRequest(Request& request)
{
    BluetoothMessage message;
    while (session && bluetooth.read(message)) {
        if (message.session != session) continue;

        request = parse(message.text);
        if (request.transaction) {
            // Old IDs never run again, including commands cancelled by OFF.
            if (request.transaction <= lastTransaction) continue;
            lastTransaction = request.transaction;
        }
        return true;
    }
    return false;
}

bool reply(const char* type, const Request& request, const char* reason = nullptr)
{
    char line[48];
    if (request.transaction)
        std::snprintf(line, sizeof(line), "%s=%s,%lu%s%s", type, request.spec->name,
                      static_cast<unsigned long>(request.transaction), reason ? "," : "", reason ? reason : "");
    else
        std::snprintf(line, sizeof(line), "%s=%s%s%s", type, request.spec->name, reason ? "," : "", reason ? reason : "");
    return bluetooth.send(line);
}

bool publish(const Status& status)
{
    const char* names[] = {"OFF", "MANUAL", "CALIBRATION", "MEASURING", "WASHING", "FAULT"};
    char line[80];
    std::snprintf(line, sizeof(line), "STATE=%s", names[static_cast<unsigned>(status.state)]);
    if (!bluetooth.send(line)) return false;

    char motors[] = {'X', 'X', 'X'};
    for (unsigned i = 0; i < sizeof(motors); ++i) {
        if (!MOTOR_HAS_HARDWARE[i] || status.motors[i] == MotorState::UNKNOWN) continue;
        motors[i] = status.motors[i] == MotorState::ON ? '1' : '0';
    }
    std::snprintf(line, sizeof(line), "MOTORS=%c,%c,%c", motors[0], motors[1], motors[2]);
    if (!bluetooth.send(line)) return false;
    std::snprintf(line, sizeof(line), "MEASURE_MOTOR=%u", status.measurementMotor);
    if (!bluetooth.send(line)) return false;

    char rpmText[20] = "-", viscosityText[24] = "-";
    if (status.rpmAvailable && std::isfinite(status.rpm) && std::abs(status.rpm) <= 99999.9)
        std::snprintf(rpmText, sizeof(rpmText), "%.2f", std::abs(status.rpm));
    if (status.measurementMotor && status.viscosity >= 0)
        std::snprintf(viscosityText, sizeof(viscosityText), "%.4f", double(status.viscosity));
    std::snprintf(line, sizeof(line), "DATA=%s,%s,-,UNKNOWN", rpmText, viscosityText);
    if (!bluetooth.send(line)) return false;
    std::snprintf(line, sizeof(line), "SOFT_MOTORS=%u,%u",
                  unsigned(status.softwareMotors[0]), unsigned(status.softwareMotors[1]));
    return bluetooth.send(line);
}

} // namespace

void setup()
{
    if (!(bluetooth.usePlainProtocol() && bluetooth.setup("ViscometerRemote", SimpleBluetooth::CLIENT)))
        std::puts("Bluetooth initialization failed");
}

bool update(State state)
{
    communicationFailed = false;
    bluetooth.update();

    const auto currentSession = bluetooth.session();
    if (currentSession == session) return false;

    const bool stopDrive = session || state == State::FAULT;
    session = currentSession;
    lastTransaction = 0;
    active = {};
    dirty = true;
    return stopDrive;
}

Command command(State state)
{
    Request pending;
    Request request;
    while (readRequest(request)) {
        if (!request.spec) {
            communicationFailed |= !bluetooth.send("ERR=UNKNOWN_COMMAND");
        } else if (request.spec->action == Command::OFF) {
            // OFF cancels any earlier candidate, even if the ACK cannot be queued.
            offAcknowledged = reply("ACK", request);
            active = request;
            return Command::OFF;
        } else if (!request.transaction && request.spec->admission != Admission::LEGACY) {
            communicationFailed |= !reply("ERR", request, "ID_REQUIRED");
        } else if (state == State::FAULT) {
            communicationFailed |= !reply("ERR", request, "DRIVE");
        } else if (pending.spec || (active.spec && request.spec->action != Command::MOTOR1OFF) ||
                   (state == State::WASHING && request.spec->admission != Admission::MOTOR_OFF)) {
            communicationFailed |= !reply("ERR", request, "BUSY");
        } else if (reply("ACK", request)) {
            pending = request;
        } else {
            communicationFailed = true;
        }
    }

    if (!pending.spec || communicationFailed || bluetooth.session() != session) return Command::NONE;
    active = pending;
    return active.spec->action;
}

void done(const Status& status, Completion completion)
{
    if (!active.spec) return;
    const Request request = active;
    active = {};

    const bool stop = request.spec->action == Command::OFF;
    if ((stop && !offAcknowledged) || !publish(status)) {
        communicationFailed = true;
    } else if (completion == Completion::FAILED) {
        communicationFailed |= !reply("ERR", request, stop ? "DRIVE" : "HARDWARE");
    } else if (!stop && completion == Completion::SOFTWARE_ONLY) {
        communicationFailed |= !reply("SOFT", request);
    } else if (completion == Completion::HARDWARE && request.spec->action != Command::WASHING) {
        communicationFailed |= !reply("DONE", request);
    }
    telemetryAt = esp_timer_get_time();
    dirty = false;

    if (stop) {
        // Discard the rest of this RX batch while recording its transaction IDs.
        Request cancelled;
        while (readRequest(cancelled)) {}
    }
}

bool telemetryDue()
{
    return session && (dirty || esp_timer_get_time() - telemetryAt >= TELEMETRY_INTERVAL_US);
}

void telemetry(const Status& status)
{
    if (publish(status)) {
        telemetryAt = esp_timer_get_time();
        dirty = false;
    } else {
        communicationFailed = true;
    }
}

bool shutdownRequired()
{
    return communicationFailed || (session && bluetooth.session() != session);
}

void disconnect()
{
    active = {};
    bluetooth.disconnect();
    session = 0;
}

} // namespace Communication
