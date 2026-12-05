#include "ChannelRadio.h"
#include "ExtensionConsole.h"

#include <cstdio>
#include <cstring>
#include <inttypes.h>
#include "ExtensionLink.h"
#include "ExtensionSignals.h"
#include "../../../iot-extension-esp32/src/config/settings.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_timer.h"

#ifdef V01_IOT_KEY_PROVISIONED
#include "esp_now.h"
#include "ExtensionLocalKey.h"
#endif

namespace channel {
namespace {
constexpr char tag[] = "IoT Extension";
constexpr int64_t maxPacketAge = 400000;
constexpr uart_port_t console = UART_NUM_0;

uint64_t randomNonce()
{
    uint64_t value;
    esp_fill_random(&value, sizeof(value));
    return value;
}

extension::Link link(extension::Role::Central, randomNonce);
Radio* radio{};
bool configured{}, consoleReady{}, wasOnline{};
QueueHandle_t consoleEvents{};
bool usbData{};
char lastLabViewStop[64]{};
bool consoleSeen{}, helloLogged{}, beatLogged{}, malformedLogged{};
uint8_t lastChannel{};
int64_t sendAt{};
char consoleLine[extension::nameSize + 1]{};
unsigned consoleLength{};
uint32_t diagnosticId{}, stopId{}, clearId{}, generation{}, pendingEvents{};
constexpr uint32_t stationBit = 1u << unsigned(extension::Input::NemaNext);
int64_t eventAt[extension::inputCount]{};
uint32_t eventCause[extension::inputCount]{};
uint32_t stationEventId{};
uint64_t stationSession{};
int64_t lastStationRejectionAt{-1};
const char* lastStationRejection{};
bool emergencyLatched{}, resumeSeen{}, recoveryAccepted{}, stationStopped{};
uint32_t pressId{};
extension::Output pressedOutput{};
void (*onEmergencyStop)(){};
bool (*commandsAllowed)(){};
bool (*automaticAllowed)(){};
struct Sample { int64_t at{-1}; bool high{}; uint32_t cause{}; };
Sample inputs[extension::inputCount], outputs[extension::outputCount], stopped;
extension::Result lastResult{};
ExtensionClassification selected{extension::Classification::Unknown, -1};

channel::ExtensionState state(const Sample& sample)
{
    return {configured && link.connected() && sample.at >= 0 &&
            esp_timer_get_time() - sample.at < IOT_REPORT_FRESH_US, sample.high, sample.at, sample.cause};
}

void logStationRejection([[maybe_unused]] uint32_t id, [[maybe_unused]] uint64_t session,
                         const char* reason, int64_t at)
{
    if (lastStationRejection && !std::strcmp(lastStationRejection, reason) &&
        at - lastStationRejectionAt < 1000000) return;
    lastStationRejection = reason;
    lastStationRejectionAt = at;
    ESP_LOGW(tag, "NEMA_NEXT rejected id=%" PRIu32 " session=%016" PRIx64 " generation=%" PRIu32 ": %s",
             id, session, generation, reason);
}

void discardStationReport(const char* reason)
{
    if (pendingEvents & stationBit) logStationRejection(stationEventId, stationSession, reason, esp_timer_get_time());
    pendingEvents &= ~stationBit;
}

const char* stationReportBlock()
{
    if (emergencyLatched) return "emergency latched";
    if (stationStopped) return "STOP or ARM confirmation pending";
    const auto interlock = state(stopped);
    if (!interlock.valid) return "STOPPED state unavailable or stale";
    if (interlock.high) return "IoT disarmed";
    return nullptr;
}

void invalidateReports()
{
    if (generation == link.generation()) return;
    discardStationReport("IoT session changed before dispatch");
    generation = link.generation();
    resumeSeen = recoveryAccepted = false;
    clearId = 0;
    for (auto& sample : inputs) sample = {};
    for (auto& sample : outputs) sample = {};
    stopped = {};
    pendingEvents = 0;
    lastStationRejection = nullptr;
    pressId = 0;
    selected = {extension::Classification::Unknown, -1};
}

void receiveReports(int64_t at)
{
    extension::Frame report;
    while (link.input(report)) {
        using extension::Kind;
        if (report.kind == Kind::Output) {
            extension::Classification category;
            if (report.value && extension::parseClassification(report.name, category)) {
                const bool inactive = category == extension::Classification::None || category == extension::Classification::Unknown;
                if (inactive || (!stationStopped && !emergencyLatched)) selected = {category, at};
                continue;
            }
            if (!std::strcmp(report.name, "STOPPED")) {
                stopped = {at, report.value};
                if (report.value) discardStationReport("IoT disarmed before dispatch");
            }
            for (unsigned i = 0; i < extension::outputCount; ++i)
                if (!std::strcmp(report.name, extension::outputNames[i])) outputs[i] = {at, report.value, report.proof};
            continue;
        }
        for (unsigned i = 0; i < extension::inputCount; ++i) {
            if (std::strcmp(report.name, extension::inputNames[i])) continue;
            if (report.kind == Kind::Input) inputs[i] = {at, report.value, report.proof};
            if (!report.value) break;
            if (i == unsigned(extension::Input::EmergencyStop)) {
                if (!emergencyLatched || clearId || recoveryAccepted || (report.kind == Kind::Input && resumeSeen)) {
                    resumeSeen = recoveryAccepted = false;
                    clearId = 0;
                    discardStationReport("emergency before dispatch");
                    eventAt[i] = at;
                    emergencyLatched = true;
                    pendingEvents |= 1u << i;
                    if (onEmergencyStop) onEmergencyStop();
                    else radio->stopExtension();
                }
            } else if (report.kind == Kind::InputEvent) {
                if (i == unsigned(extension::Input::EmergencyResume) && emergencyLatched)
                    resumeSeen = true; // IoT qualifies this edge against the physical STOP.
                if (i == unsigned(extension::Input::NemaNext)) {
                    if (const auto* reason = stationReportBlock()) {
                        logStationRejection(report.id, report.extension, reason, at);
                        break;
                    }
                    stationEventId = report.id;
                    stationSession = report.extension;
                    ESP_LOGI(tag, "NEMA_NEXT received id=%" PRIu32 " session=%016" PRIx64
                             " generation=%" PRIu32 " cause=%" PRIu32,
                             report.id, report.extension, generation, report.proof);
                }
                eventAt[i] = at;
                eventCause[i] = report.proof;
                pendingEvents |= 1u << i;
            }
            break;
        }
    }
}

void printState(const char* name, const Sample& sample)
{
    const auto value = state(sample);
    ESP_LOGI(tag, "%s %s", name, !value.valid ? "UNKNOWN" : value.high ? "HIGH" : "LOW");
}

void consoleCommand(const char* name)
{
    if (!std::strcmp(name, "STATUS")) {
        ESP_LOGI(tag, "%s", radio->extensionConnected() ? "Connected" : "Not connected");
        printState("STOPPED", stopped);
        if (lastLabViewStop[0]) ESP_LOGI("LabVIEW", "Last stop: %s", lastLabViewStop);
        ESP_LOGI(tag, "Servo target: %s", extension::classificationName(radio->extensionClassification().value));
        return;
    }
    if (!std::strcmp(name, "INPUTS")) {
        for (unsigned i = 0; i < extension::inputCount; ++i) printState(extension::inputNames[i], inputs[i]);
        return;
    }
    if (!std::strcmp(name, "OUTPUTS")) {
        for (unsigned i = 0; i < extension::outputCount; ++i) printState(extension::outputNames[i], outputs[i]);
        return;
    }
    ESP_LOGI(tag, "%s requested", name);
    if (!std::strcmp(name, "STOP")) {
        if (onEmergencyStop) onEmergencyStop();
        diagnosticId = radio->stopExtension();
        if (!diagnosticId) ESP_LOGW(tag, "IoT STOP unconfirmed; link unavailable");
        return;
    }
    // The diagnostic terminal has no actuator owner. STOP above and read-only PING
    // remain available. Actual output and clear requests require a local mode owner.
    if (std::strcmp(name, "PING")) { ESP_LOGW(tag, "Diagnostic command ignored"); return; }
    if (!radio->extensionConnected()) {
        ESP_LOGI(tag, "Not connected");
        return;
    }
    const auto id = radio->commandExtension(name);
    if (!id) {
        ESP_LOGW(tag, "%s rejected or busy", name);
        return;
    }
    diagnosticId = id;
    ESP_LOGI(tag, "Sending %s, ID=%lu", name, static_cast<unsigned long>(id));
}

void setupConsole()
{
    // The boot console already configures UART0 baud and TX. Explicitly bind its RX
    // pad and enable delivery of short lines, even when only a few bytes arrive.
    auto error = uart_is_driver_installed(console) ? ESP_OK :
        uart_driver_install(console, 1024, 1024, 32, &consoleEvents, 0);
    if (error == ESP_OK) error = uart_set_pin(console, UART_PIN_NO_CHANGE, 3, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (error == ESP_OK) error = uart_set_rx_full_threshold(console, 6);
    if (error == ESP_OK) error = uart_set_rx_timeout(console, 2);
    consoleReady = error == ESP_OK;
    if (consoleReady) ESP_LOGI(tag, "UART0 RX GPIO3 ready; type PING then Enter");
    else ESP_LOGW(tag, "UART0 RX setup: %s", esp_err_to_name(error));
}

void readConsole()
{
    if (!consoleReady || usbData) return;
    if (consoleEvents && !usbReceiveHealthy()) {
        consoleLength = 0;
        uart_flush_input(console);
        return;
    }
    for (unsigned i = 0; i < 32; ++i) {
        uint8_t byte;
        if (uart_read_bytes(console, &byte, 1, 0) != 1) break;
        if (!consoleSeen) {
            consoleSeen = true;
            ESP_LOGI(tag, "UART0 RX active");
        }
        if (byte == '\r' || byte == '\n') {
            if (consoleLength && consoleLength < extension::nameSize) {
                consoleLine[consoleLength] = 0;
                consoleCommand(consoleLine);
            }
            consoleLength = 0;
        } else if (consoleLength < sizeof(consoleLine)) {
            consoleLine[consoleLength++] = char(byte);
        }
    }
}
}

bool usbReceiveHealthy()
{
    if (!consoleEvents) return false;
    uart_event_t event{};
    for (unsigned i=0; i<32; ++i) {
        if (!xQueueReceive(consoleEvents, &event, 0)) return true;
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
            event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR || event.type == UART_BREAK)
            return false;
    }
    return false; // Saturated event queue: the driver may have lost an error indication.
}

bool selectUsbData(bool selected,const char* stopReason)
{
    if (!selected && stopReason) std::snprintf(lastLabViewStop,sizeof(lastLabViewStop),"%s",stopReason);
    if (!consoleReady || !consoleEvents) return false;
    usbData = selected;
    consoleLength = 0;
    xQueueReset(consoleEvents);
    if (uart_flush_input(console) != ESP_OK ||
        uart_set_rx_full_threshold(console, selected ? 64 : 6) != ESP_OK) {
        usbData = false;
        return false;
    }
    return true;
}

void Radio::startExtension(const uint8_t (&mac)[6], void (*emergencyStop)(), bool (*allow)(), bool (*allowAutomatic)())
{
    radio = this;
    onEmergencyStop = emergencyStop;
    commandsAllowed = allow;
    automaticAllowed = allowAutomatic;
    setupConsole();
    ESP_LOGI(tag, "Local " MACSTR ", peer " MACSTR ", channel %u",
             MAC2STR(centralMac), MAC2STR(mac), unsigned(current()));
    if (!extension::unicast(mac)) {
        ESP_LOGW(tag, "IoT Station MAC unconfigured; see Central src/config/definitions.h");
        return;
    }

#ifdef V01_IOT_KEY_PROVISIONED
    configured = addExtensionPeer(mac, extensionKeys + ESP_NOW_KEY_LEN);
#endif
    if (!configured) {
        ESP_LOGW(tag, "Encrypted IoT peer unavailable; check pair key and Central radio");
        return;
    }
    ESP_LOGI(tag, "Encrypted STA peer registered");
}

void Radio::updateExtension(bool retuning)
{
    if (!configured) {
        readConsole();
        return;
    }
    const auto now = esp_timer_get_time();
    const auto actual = current();
    const bool overflow = extensionOverflowed();
    if (actual != lastChannel || overflow) {
        if (overflow) ESP_LOGW(tag, "RX queue overflow; restarting handshake");
        if (lastChannel && actual != lastChannel)
            ESP_LOGI(tag, "Central channel changed %u -> %u; restarting handshake", unsigned(lastChannel), unsigned(actual));
        helloLogged = malformedLogged = false;
        flushExtension();
        link.reset(now);
        if (wasOnline) {
            wasOnline = false;
            ESP_LOGI(tag, "Disconnected, channel %u", unsigned(actual));
        }
        lastChannel = actual;
    }

    invalidateReports();
    ExtensionPacket packet;
    for (unsigned i = 0; i < 4 && readExtension(packet); ++i) {
        if (now - packet.received >= maxPacketAge) continue;
        const auto event = link.receive(packet.data, packet.size, now);
        invalidateReports();
        receiveReports(packet.received);
        if (event == extension::Event::Offer) {
            beatLogged = false;
            ESP_LOGI(tag, "OFFER received");
        }
        if (event == extension::Event::Malformed && !malformedLogged) {
            malformedLogged = true;
            ESP_LOGW(tag, "Malformed frame from the registered IoT peer");
        }
    }
    sendAt = now;
    const auto transmit = +[](const extension::Frame& frame) {
        char wire[extension::payloadLimit];
        static_assert(sizeof(wire) == sizeof(ExtensionPacket::data));
        const size_t size = extension::encode(wire, frame);
        if (!size || !radio->sendExtension(wire, size, sendAt)) return false;
        if (frame.kind == extension::Kind::Hello && !helloLogged) {
            helloLogged = true;
            ESP_LOGI(tag, "HELLO queued, channel %u", unsigned(lastChannel));
        }
        if (frame.kind == extension::Kind::Beat && !beatLogged) {
            beatLogged = true;
            ESP_LOGI(tag, "BEAT queued");
        }
        return true;
    };
    link.update(now, actual && !retuning ? transmit : nullptr);
    invalidateReports();
    if (wasOnline != link.connected()) {
        wasOnline = link.connected();
        if (!wasOnline) helloLogged = false;
        ESP_LOGI(tag, "%s, channel %u", wasOnline ? "STATUS verified; connected" : "Link lost; discovering peer",
                 unsigned(actual));
    }

    extension::Result result;
    if (link.result(result)) {
        if (result.id == pressId && result.code != extension::ResultCode::Ok) pressId = 0;
        if (clearId == result.id) {
            recoveryAccepted = result.code == extension::ResultCode::Ok && emergencyLatched;
            if (result.code == extension::ResultCode::Ok && !emergencyLatched) {
                stationStopped = false;
            }
            clearId = 0;
        }
        if (diagnosticId == result.id || stopId == result.id) {
            if (diagnosticId == result.id) diagnosticId = 0;
            if (stopId == result.id) stopId = 0;
            const char* text = "Link lost";
            switch (result.code) {
            case extension::ResultCode::Ok: text = "ACK received"; break;
            case extension::ResultCode::Unsupported: text = "ERR unsupported command"; break;
            case extension::ResultCode::Timeout: text = "Application ACK timeout"; break;
            case extension::ResultCode::Denied: text = "ERR denied"; break;
            case extension::ResultCode::Unconfigured: text = "ERR servo configuration"; break;
            case extension::ResultCode::GpioError: text = "ERR GPIO error"; break;
            case extension::ResultCode::LinkLost: break;
            }
            ESP_LOGI(tag, "%s, ID=%lu", text, static_cast<unsigned long>(result.id));
        }
        lastResult = result;
    }
    readConsole();
}

bool Radio::extensionConnected() const { return configured && link.connected(); }
ExtensionState Radio::extensionStopped() const { return state(stopped); }
uint32_t Radio::extensionGeneration() const { return link.generation(); }

uint32_t Radio::commandExtension(const char* name)
{
    if (!configured || !name) return 0;
    if (!std::strcmp(name, "STOP")) return stopExtension();
    // A console string or generic output call cannot supply physical touch evidence.
    extension::Output output;
    bool high;
    const bool digital = extension::parseOutputCommand(name, output, high);
    if (digital && (output == extension::Output::LeftRequest || output == extension::Output::RightRequest))
        return high ? 0 : setExtensionRequest(output, false, 0);

    const bool clearing = !std::strcmp(name, "CLEAR_STOP");
    if (std::strcmp(name, "PING")) {
        if ((commandsAllowed && !commandsAllowed()) || emergencyLatched) return 0;
        if (!digital && !clearing && std::strcmp(name, "PUMP_START") && std::strcmp(name, "PUMP_STOP")) return 0;
    }
    const auto id = link.command(name, esp_timer_get_time());
    if (clearing && id) {
        clearId = id;
        stationStopped = true;
        discardStationReport("ARM requested before dispatch");
        stopped = {};
    }
    return id;
}

uint32_t Radio::setExtensionOutput(extension::Output signal, bool high)
{
    const unsigned i = unsigned(signal);
    if (i >= extension::outputCount) return 0;
    if (signal == extension::Output::Pump) return high ? startExtensionPump() : stopExtensionPump();
    char name[extension::nameSize];
    std::snprintf(name, sizeof(name), "%s_%s", extension::outputNames[i], high ? "ON" : "OFF");
    return commandExtension(name);
}

uint32_t Radio::setExtensionRequest(extension::Output signal, bool pressed, int64_t evidenceAt)
{
    using extension::Output;
    if ((signal != Output::LeftRequest && signal != Output::RightRequest) || !extensionConnected()) return 0;
    const bool left = signal == Output::LeftRequest;
    const auto now = esp_timer_get_time();
    const char* off = left ? "LEFT_REQUEST_OFF" : "RIGHT_REQUEST_OFF";
    if (!pressed) {
        if (signal == pressedOutput) pressId = 0;
        return link.command(off, now);
    }

    const auto interlock = extensionStopped();
    if (pressId || !interlock.valid || interlock.high || stationStopped || emergencyLatched ||
        (commandsAllowed && !commandsAllowed()) || evidenceAt < 0 || evidenceAt > now ||
        now - evidenceAt >= IOT_REQUEST_EVIDENCE_US) return 0;
    const auto id = link.command(left ? "LEFT_REQUEST_ON" : "RIGHT_REQUEST_ON", now);
    if (!id) return 0;
    if (!link.refreshRequest(id, evidenceAt)) {
        link.command(off, now);
        return 0;
    }
    pressedOutput = signal;
    pressId = id;
    return id;
}

bool Radio::renewExtensionRequest(extension::Output signal, int64_t evidenceAt)
{
    const auto interlock = extensionStopped();
    const auto now = esp_timer_get_time();
    return pressId && pressedOutput == signal && interlock.valid && !interlock.high &&
           !stationStopped && !emergencyLatched && (!commandsAllowed || commandsAllowed()) &&
           evidenceAt >= 0 && evidenceAt <= now && now - evidenceAt < IOT_REQUEST_EVIDENCE_US &&
           link.refreshRequest(pressId, evidenceAt);
}

namespace {
uint32_t autoCommand(extension::AutoCommand cmd, uint32_t maxHoldMs = 0)
{
    if (!automaticAllowed || !automaticAllowed() || emergencyLatched || stationStopped ||
        !state(stopped).valid || stopped.high) return 0;
    return link.command(extension::autoNames[unsigned(cmd)], esp_timer_get_time(), maxHoldMs);
}
}

uint32_t Radio::automaticFeed(bool left, bool initial, uint32_t maxHoldMs)
{
    using extension::AutoCommand;
    const auto cmd = initial ? (left ? AutoCommand::PrimeLeft : AutoCommand::PrimeRight) :
                               (left ? AutoCommand::FeedLeft : AutoCommand::FeedRight);
    return autoCommand(cmd, maxHoldMs);
}
uint32_t Radio::startAutomaticPump() { return autoCommand(extension::AutoCommand::Pump); }
uint32_t Radio::closeAutomaticFeed() { return autoCommand(extension::AutoCommand::FeedOff); }
uint32_t Radio::automaticDone(bool high)
{
    return autoCommand(high ? extension::AutoCommand::DoneOn : extension::AutoCommand::DoneOff);
}

ExtensionClassification Radio::extensionClassification() const
{
    if (extensionConnected() && selected.receivedAt >= 0 &&
        esp_timer_get_time() - selected.receivedAt < IOT_REPORT_FRESH_US) return selected;
    return {extension::Classification::Unknown, -1};
}

uint32_t Radio::selectClassification(extension::Classification target)
{
    using extension::Classification;
    if (target != Classification::High && target != Classification::Low && target != Classification::Waste) return 0;
    const auto interlock = extensionStopped();
    if (!interlock.valid || interlock.high || stationStopped || emergencyLatched ||
        (commandsAllowed && !commandsAllowed())) return 0;
    return link.command(extension::classificationName(target), esp_timer_get_time());
}

uint32_t Radio::startExtensionPump() { return commandExtension("PUMP_START"); }
uint32_t Radio::stopExtensionPump() { return commandExtension("PUMP_STOP"); }
uint32_t Radio::clearExtensionStop() { return commandExtension("CLEAR_STOP"); }

uint32_t Radio::stopExtension()
{
    stationStopped = true;
    pressId = 0;
    selected = {extension::Classification::Unknown, -1};
    discardStationReport("STOP requested before dispatch");
    if (!configured) return 0;
    clearId = 0;
    recoveryAccepted = false;
    lastResult = {};
    const auto id = link.command("STOP", esp_timer_get_time());
    if (id && id != stopId) {
        stopId = id;
        for (auto& sample : outputs) sample = {};
        stopped = {};
    }
    return id;
}

bool Radio::readExtensionResult(uint32_t& id, ExtensionResult& reply)
{
    if (!lastResult.id) return false;
    id = lastResult.id;
    switch (lastResult.code) {
    case extension::ResultCode::Ok: reply = ExtensionResult::Ok; break;
    case extension::ResultCode::Unsupported: reply = ExtensionResult::Unsupported; break;
    case extension::ResultCode::Timeout: reply = ExtensionResult::Timeout; break;
    case extension::ResultCode::LinkLost: reply = ExtensionResult::LinkLost; break;
    case extension::ResultCode::Denied: reply = ExtensionResult::Denied; break;
    case extension::ResultCode::Unconfigured: reply = ExtensionResult::Unconfigured; break;
    case extension::ResultCode::GpioError: reply = ExtensionResult::GpioError; break;
    }
    lastResult = {};
    return true;
}

ExtensionState Radio::getExtensionInput(extension::Input signal) const
{
    const auto i = unsigned(signal);
    return i < extension::inputCount ? state(inputs[i]) : ExtensionState{};
}

ExtensionState Radio::getExtensionOutput(extension::Output signal) const
{
    const auto i = unsigned(signal);
    return i < extension::outputCount ? state(outputs[i]) : ExtensionState{};
}

bool Radio::readExtensionEvent(extension::Input& signal, int64_t* receivedAt, uint32_t* cause, uint32_t* id)
{
    if (!extensionConnected()) return false;
    for (unsigned i = 0; i < extension::inputCount; ++i) {
        if (!(pendingEvents & (1u << i))) continue;
        pendingEvents &= ~(1u << i);
        const bool station = i == unsigned(extension::Input::NemaNext);
        if (station && esp_timer_get_time() - eventAt[i] >= maxPacketAge) {
            logStationRejection(stationEventId, stationSession, "expired before dispatch", esp_timer_get_time());
            continue;
        }
        if (receivedAt) *receivedAt = eventAt[i];
        if (cause) *cause = eventCause[i];
        if (id) *id = station ? stationEventId : 0;
        signal = extension::Input(i);
        return true;
    }
    return false;
}

bool Radio::extensionEmergencyLatched() const { return emergencyLatched; }
bool Radio::extensionResumeSeen() const { return resumeSeen; }

uint32_t Radio::armAfterEmergency()
{
    const auto physical = getExtensionInput(extension::Input::EmergencyStop);
    if (!extensionConnected() || !emergencyLatched || !resumeSeen || !physical.valid || physical.high) return 0;
    clearId = link.command("CLEAR_STOP", esp_timer_get_time());
    if (clearId) stopped = {};
    return clearId;
}

bool Radio::finishEmergencyRecovery()
{
    const auto physical = getExtensionInput(extension::Input::EmergencyStop);
    const auto interlock = extensionStopped();
    if (!recoveryAccepted || !resumeSeen || !physical.valid || physical.high || !interlock.valid || interlock.high) return false;
    emergencyLatched = resumeSeen = recoveryAccepted = stationStopped = false;
    return true;
}
}
