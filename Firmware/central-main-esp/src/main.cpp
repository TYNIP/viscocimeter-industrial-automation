#include <cstring>
#include <initializer_list>
#include <inttypes.h>
#include "../../iot-extension-esp32/src/IoT/ExtensionSignals.h"
#include "SimpleBluetooth.h"
#include "SimpleBuzzer.h"
#include "SimpleColor.h"
#include "SimpleDFPlayer.h"
#include "ChannelRadio.h"
#include "ChannelTransaction.h"
#include "SimpleLCD_I2C.h"
#include "SimpleNema.h"
#include <Nextion/NextionAPP.h>
#include "config/definitions.h"
#include "config/settings.h"
#include "process/manual/Manual.h"
#include "process/automatic/AutomaticHardware.h"
#include "system/ColorData.h"
#include "system/LiveData.h"
#include "labview/LabViewControl.h"
#include <labview/LabViewSerial.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

int64_t remoteEntryAt = 0;
uint32_t remoteEntryDepartures{};

enum class Mode { IDLE = 0, AUTOMATIC = 2, MANUAL = 3, REMOTE = 4, LABVIEW = 5 };

namespace {
SimpleBluetooth bluetooth;
channel::Radio espNow;
channel::Session cameraSession(channel::Role::central);
channel::Transaction cameraTransaction(channel::Role::central);
SimpleDFPlayer dfplayer;
SimpleBuzzer buzzer;
Nextion nextion;
SimpleLCD_I2C lcd;
SimpleNEMA nemaX, nemaY;
Manual manual;
Automatic autoSequence;
AutomaticHardware autoHardware(autoSequence, manual, espNow, nemaX, nemaY);
// No agreed run/abort or reconciliation signal exists in the installed Ladder.
AutomaticSite automaticSite;
uint32_t autoSelection{}, autoDepartures{};
int64_t autoEntryAt{};
bool autoEngaged{};
LiveData liveData;
COLORSENSOR colorsensor;
ColorData colorData;
Mode mode = Mode::IDLE;

int64_t labViewEntryAt{};
uint32_t labViewPageGeneration{};
bool labViewOpen{}, labViewStopEvent{};
const char* labViewStopReason{};
uint8_t visionSections[3]{3,3,3};

bool hardwareReady = false, errorLatched = false;
bool stopRequested = false, actionPending = false, stopReplyPending = false;
Nextion::Event actionEvent, stopEvent;

enum class Cancellation { None, Mode, Viscometer, Arduino };
Cancellation cancellation = Cancellation::None;
Nextion::Event cancellationEvent;
bool modeCancelled{}, viscometerOwned{}, arduinoOwned{}, iotStopUnconfirmed{};
bool cancellationViscometer{}, cancellationIoT{}, cancellationIoTAck{};
uint32_t cancellationIoTId{};
int64_t cancellationAt{};
uint8_t stopResult = Nextion::LINK_ERROR;
const char* systemText = "Select a mode";
int64_t lastVisionRx = -1;
bool requireModePage = false, homeOnStartup = true;
bool networkConnectionFailed = false;
const char* manualText = nullptr;

using extension::Output;
using extension::Classification;
constexpr Classification servoButtons[]{Classification::High, Classification::Low, Classification::Waste};
constexpr Output arduinoOutputs[] = {
    Output::LeftRequest, Output::RightRequest, Output::InitialReady, Output::MeasurementDone,
    Output::Fan, Output::Pump, Output::Count, Output::Count, Output::Count, // Buttons 7–9 select a servo target.
    Output::StorageHighFull, Output::StorageMediumFull, Output::StorageWasteFull
};
enum class ArduinoWork { None, Arm, Output, Classify };
struct {
    ArduinoWork work{};
    Output output{};
    bool high{};
    uint32_t id{};
    int64_t at{};
    Classification category{};
} arduino;
// A new press may wait for a preceding LOW to be confirmed; renewals never start a gesture.
struct {
    Output held = Output::Count, signal = Output::Count;
    int64_t evidenceAt{}, sentAt{};
    uint32_t id{};
    bool high{}, confirmed{};
} requestButton;
bool arduinoPresent{};
uint32_t arduinoGeneration{};
bool stationMoving{};
uint32_t stationGeneration{}, stationEventId{};
int64_t stationDeadline{};
int64_t arduinoPageSince{};
const char* arduinoText = "Press ARM to enable outputs";

struct {
    bool active{}, instrument{}, arming{}, acknowledged{}, stopFailed{}, showPanel{};
    uint32_t ticket{}, generation{};
    int64_t issued{}, retryOffAt{}, readySince{-1};
    const char* status{};
} emergency;

void cancelArduinoWork()
{
    arduino = {};
}
void clearObsoleteConfigurationMarker()
{
    if (nvs_flash_init() != ESP_OK) return;
    nvs_handle_t handle;
    auto result = nvs_open("central", NVS_READWRITE, &handle);
    if (result == ESP_OK) {
        result = nvs_erase_key(handle, "maint");
        if (result == ESP_OK) result = nvs_commit(handle);
        nvs_close(handle);
    }
    if (result != ESP_OK && result != ESP_ERR_NVS_NOT_FOUND)
        ESP_LOGW("Configuration", "Could not remove obsolete marker: %d", int(result));
}

constexpr uint16_t AUDIO_BT_WAITING = 1;
constexpr uint16_t AUDIO_BT_CONNECTED = 2;
constexpr uint16_t AUDIO_BT_LOST = 3;
// Duraciones medidas, con 200 ms de margen incluido.
constexpr uint64_t AUDIO_BT_WAITING_US   = 3608000;
constexpr uint64_t AUDIO_BT_CONNECTED_US = 5648000;
constexpr uint64_t AUDIO_BT_LOST_US      = 2024000;

constexpr int usedPins[] = {GPIO_NUM_1, GPIO_NUM_3, NEMA_X_STEP, NEMA_X_DIR, NEMA_Y_STEP,
                            NEMA_Y_DIR, NEMA_Y_LIMIT_SWITCH, NEXTION_TX, NEXTION_RX, LCD_SDA, LCD_SCL,
                            BUZZER_PIN};

constexpr int colorPinConflict(const uint8_t (&pins)[3])
{
    constexpr int reservedPins[] = {DFPLAYER_TX, DFPLAYER_POWER, GPIO_NUM_27, GPIO_NUM_32, GPIO_NUM_33};
    for (int pin : pins) {
        for (int used : usedPins)
            if (pin == used) return pin;
        for (int reserved : reservedPins)
            if (pin == reserved) return pin;
    }
    return -1;
}

bool setupColorSensor(const uint8_t (&pins)[3])
{
    if (!colorsensor.setup(pins, COLOR_SAMPLING_TIME, COLOR_FILTER_SETTLE_US, COLOR_WINDOW_LATE_US)) {
        COLORSENSOR::Acquisition acquisition;
        colorsensor.read(acquisition);
        ESP_LOGE("Color", "Sensor initialization failed | %s | esp_err=%d | INVALID",
                 acquisition.failure ? acquisition.failure : "ALREADY_INITIALIZED", int(acquisition.error));
        return false;
    }

    ESP_LOGI("Color", "PCNT initialized; waiting for RGB");
    return true;
}

void updateColorSensor()
{
    static int64_t nextReportAtUs = 0;
    static COLORSENSOR::Acquisition acquisition;
    static ColorAnalysis analysis;

    const auto now = esp_timer_get_time();
    if (colorsensor.read(acquisition)) {
        analysis = acquisition.failure
            ? ColorAnalysis{{}, {}, {}, acquisition.failure}
            : analyzeColor(acquisition.hz, acquisition.sampledAtUs);
        colorData = analysis.sample;
    }

    auto& sample = colorData;
    if (sample.valid && now - sample.updatedAtUs >= COLOR_FRESHNESS_US) {
        sample = {};
        analysis.reason = "STALE_SAMPLE";
    }

    if (now < nextReportAtUs) return;
    nextReportAtUs = now + COLOR_LOG_INTERVAL_US;
    const auto& hz = acquisition.hz;
    const auto& c = analysis.compensated;
    const auto& q = analysis.chromaticity;
    const auto& p = acquisition.pulses;
    const auto& us = acquisition.windowUs;
    const char* reason = analysis.reason;
    const char* state = acquisition.failure || !acquisition.sampledAtUs ? "INVALID" : "VALID";
    ESP_LOGI("Color", "RAW_HZ=%.0f,%.0f,%.0f | COMP=%.3f,%.3f,%.3f | CHROMA=%.3f,%.3f,%.3f | "
                      "RGB=%d,%d,%d | %s | %s | ACQ=%s | PULSES=%d,%d,%d | US=%u,%u,%u | ERR=%d | REASON=%s",
             double(hz[0]), double(hz[1]), double(hz[2]), double(c[0]), double(c[1]), double(c[2]),
             double(q[0]), double(q[1]), double(q[2]), sample.red, sample.green, sample.blue,
             colorName(sample.color), viscosityTypeName(sample.viscosityType), state, p[0], p[1], p[2],
             unsigned(us[0]), unsigned(us[1]), unsigned(us[2]), int(acquisition.error),
             reason ? reason : (acquisition.sampledAtUs ? "NONE" : "NO_SAMPLE"));
}

bool setupBluetoothAudio()
{
    for (int pin : usedPins) {
        if (pin == DFPLAYER_TX || pin == DFPLAYER_POWER) {
            ESP_LOGW("Central", "DFPlayer deshabilitado: GPIO%d en uso", pin);
            return false;
        }
    }
    if (!dfplayer.setup(DFPLAYER_TX, DFPLAYER_POWER)) {
        ESP_LOGW("Central", "No se pudo configurar el DFPlayer");
        return false;
    }
    dfplayer.on();
    return true;
}

void updateBluetoothAudio(uint32_t previousSession, uint32_t session)
{
    static bool initialWaiting = true;
    static bool waitingAfterLoss = false;
    static bool nextIsConnection = true;
    static uint32_t pendingTransitions = 0;
    static uint64_t nextAudioUs = 0;

    // Las transiciones alternan: basta contarlas mientras el audio está ocupado.
    if (previousSession != session) {
        if (previousSession) ++pendingTransitions;
        if (session) ++pendingTransitions;
    }

    dfplayer.update();
    if (!dfplayer.ready() || uint64_t(esp_timer_get_time()) < nextAudioUs) return;

    uint16_t track = 0;
    if (initialWaiting) track = AUDIO_BT_WAITING;
    else if (pendingTransitions) track = nextIsConnection ? AUDIO_BT_CONNECTED : AUDIO_BT_LOST;
    else if (waitingAfterLoss && !session) track = AUDIO_BT_WAITING;
    if (!track || !dfplayer.play(track)) return;

    if (track == AUDIO_BT_WAITING) {
        initialWaiting = false;
        waitingAfterLoss = false;
        nextAudioUs = uint64_t(esp_timer_get_time()) + AUDIO_BT_WAITING_US;
    } else {
        --pendingTransitions;
        nextIsConnection = !nextIsConnection;
        waitingAfterLoss = track == AUDIO_BT_LOST;
        nextAudioUs = uint64_t(esp_timer_get_time()) +
                      (waitingAfterLoss ? AUDIO_BT_LOST_US : AUDIO_BT_CONNECTED_US);
    }
}

Manual::Action freeAction(uint8_t action)
{
    switch (action) {
    case 1: return Manual::Action::LEFT;
    case 2: return Manual::Action::RIGHT;
    case 3: return Manual::Action::CAL_AIR;
    case 4: return Manual::Action::CAL_LIQUID;
    case 5: return Manual::Action::MEASURE;
    case 6: return Manual::Action::WASH;
    case 7: return Manual::Action::DRY;
    default: return Manual::Action::NONE;
    }
}

uint8_t manualResult(Manual::Error error)
{
    switch (error) {
    case Manual::Error::NONE: return Nextion::OK;
    case Manual::Error::ACK_TIMEOUT:
    case Manual::Error::OPERATION_TIMEOUT: return Nextion::ACK_TIMEOUT;
    case Manual::Error::ACQUISITION_FAILED:
    case Manual::Error::MEASUREMENT_INVALID: return Nextion::SENSOR_ERROR;
    case Manual::Error::ROTATION_FAILED:
    case Manual::Error::REMOTE_FAILED: return Nextion::MOTOR_FAULT;
    case Manual::Error::ARDUINO_UNAVAILABLE:
    case Manual::Error::NOT_CONFIGURED:
    case Manual::Error::RECONNECT_REQUIRED: return Nextion::NOT_CONFIGURED;
    case Manual::Error::INVALID_ACTION: return Nextion::INVALID_ARGUMENT;
    default: return Nextion::LINK_ERROR;
    }
}

const char* manualError()
{
    switch (manual.result().error) {
    case Manual::Error::LINK_LOST: return "Bluetooth connection lost. Operation aborted.";
    case Manual::Error::SEND_FAILED: return "Bluetooth send failed.";
    case Manual::Error::ACK_TIMEOUT: return "Remote ACK timed out.";
    case Manual::Error::OPERATION_TIMEOUT: return "Operation timed out. Verify equipment.";
    case Manual::Error::ROTATION_FAILED: return manual.instrumentStatus();
    case Manual::Error::ACQUISITION_FAILED: return "ACQUISITION FAILED";
    case Manual::Error::MEASUREMENT_INVALID: return "MEASUREMENT INVALID";
    case Manual::Error::REMOTE_FAILED: return "Remote reported ERR.";
    default: return "Stop unconfirmed. Verify equipment.";
    }
}

bool arduinoOutputsIdle()
{
    if (iotStopUnconfirmed || requestButton.signal != Output::Count || requestButton.held != Output::Count) return false;
    if (!arduinoOwned) return true;
    if (arduino.work != ArduinoWork::None || espNow.extensionClassification().value != Classification::None) return false;
    for (unsigned i = 0; i < extension::outputCount; ++i) {
        const auto sample = espNow.getExtensionOutput(Output(i));
        if (!sample.valid || sample.high) return false;
    }
    return true;
}

const char* modeEntryBlock()
{
    if (emergency.active || espNow.extensionEmergencyLatched()) return "emergency";
    if (homeOnStartup || !nextion.connected()) return "Nextion startup";
    if (!hardwareReady || errorLatched) return "hardware or controller fault";
    if (stopRequested || stopReplyPending || cancellation != Cancellation::None || modeCancelled) return "STOP or recovery";
    if (mode != Mode::IDLE) return "mode already active";
    if (actionPending || manual.state() != Manual::State::IDLE || manual.motorRunning()) return "Manual operation pending";
    if (!arduinoOutputsIdle()) return "Arduino outputs unconfirmed";
    return nullptr;
}

bool canSelectMode()
{
    return modeEntryBlock() == nullptr;
}

bool visionFresh(int64_t now = esp_timer_get_time())
{
    return lastVisionRx >= 0 && now - lastVisionRx < VISION_TIMEOUT_US;
}

bool automaticPermitted()
{
    return hardwareReady && !errorLatched && !stopRequested && !stopReplyPending && !modeCancelled &&
           !iotStopUnconfirmed && cancellation == Cancellation::None && !stationMoving &&
           !cameraTransaction.switching() && nextion.connected() &&
           ((mode == Mode::AUTOMATIC && nextion.page() == Nextion::AUTO) ||
            (mode == Mode::LABVIEW && nextion.page() == Nextion::LABVIEW));
}

Automatic::Inputs automaticInputs(int64_t now)
{
    return autoHardware.inputs(now, bluetooth.session(), colorData, visionSections,
        visionFresh(now) ? lastVisionRx : -1, automaticSite, automaticPermitted());
}

int selectedAutomaticSlot()
{
    for (unsigned i=0; i<autoSequence.count(); ++i) {
        const auto* r = autoSequence.slot(i);
        if (autoSelection && r->id == autoSelection && !r->reserved) return int(i);
    }
    return -1;
}

void cancelAutomatic(const char* reason)
{
    if (autoEngaged || autoSequence.owner() != Automatic::Owner::None) {
        automaticSite.runPermission = automaticSite.reconciled = false;
        automaticSite.dischargeClearUs = -1;
        autoSequence.stop(reason);
    }
    autoHardware.reset();
    autoEngaged = false;
    autoSelection = 0;
}

void cancelStationMove(const char* reason);
void stopLabView(const char* reason, const Nextion::Event* event=nullptr);

void stopSystem(const char* reason, bool fault = false, bool correlated = false)
{
    if (emergency.active) return; // The checked emergency STOP owns both shutdown transactions.
    if (mode == Mode::LABVIEW || (mode == Mode::AUTOMATIC && (autoEngaged || labViewStopReason))) {
        stopLabView(reason);
        // The checked cancellation and physical interlocks govern re-entry after link recovery.
        return;
    }
    cancelStationMove(reason);
    nemaX.stop();
    nemaY.stop();
    cancelArduinoWork();
    requestButton = {};
    nextion.enableArduinoTouch(false);
    espNow.stopExtension();
    arduinoText = "STOP requested";
    errorLatched |= fault || (!correlated && manual.state() == Manual::State::ERROR);
    if (stopRequested) return; // No duplicar OFF ni reiniciar sus temporizadores.

    // STOP covers NEMA and the Viscometer. Central cannot verify external Arduino equipment.
    manual.stop(bluetooth.connected(), correlated);
    mode = Mode::IDLE;
    stopRequested = true;
    systemText = reason;
}

void emergencyStop()
{
    if (!espNow.extensionEmergencyLatched()) {
        stopSystem("STOP requested", false, true);
        buzzer.play(SimpleBuzzer::STOP);
        return;
    }
    nemaX.stop();
    nemaY.stop();
    cancelStationMove("EMERGENCY STOP");
    const bool instrument = emergency.instrument || bluetooth.connected() || viscometerOwned ||
        (cancellation != Cancellation::None && cancellationViscometer) || manual.armed() || manual.motorRunning() || manual.remoteStopUnconfirmed() ||
        labview::ownsInstrument();
    if (actionPending) nextion.complete(actionEvent, Nextion::LINK_ERROR);
    if (stopReplyPending) nextion.complete(stopEvent, Nextion::LINK_ERROR);
    if (cancellation != Cancellation::None && (!labViewStopReason || labViewStopEvent))
        nextion.complete(cancellationEvent, Nextion::LINK_ERROR);
    if (labViewOpen) { labview::end("EMERGENCY STOP"); labViewOpen = false; }
    cancelAutomatic("EMERGENCY STOP");
    automaticSite.runPermission = automaticSite.reconciled = false;
    automaticSite.dischargeClearUs = -1;
    cancelArduinoWork();
    requestButton = {};
    nextion.enableArduinoTouch(false);
    cancellation = Cancellation::None;
    cancellationIoT = cancellationViscometer = labViewStopEvent = false;
    cancellationIoTId = 0;
    labViewStopReason = nullptr;
    actionPending = stopReplyPending = stopRequested = modeCancelled = false;
    mode = Mode::IDLE;
    requireModePage = iotStopUnconfirmed = true;
    manual.stop(instrument, true);
    emergency = {};
    emergency.active = emergency.showPanel = true;
    emergency.instrument = instrument;
    emergency.generation = espNow.extensionGeneration();
    emergency.ticket = espNow.stopExtension();
    emergency.issued = esp_timer_get_time();
    emergency.retryOffAt = emergency.issued + ARDUINO_PANEL_CONFIRM_US;
    systemText = emergency.status = "EMERGENCY STOP";
    buzzer.play(SimpleBuzzer::STOP);
    ESP_LOGW("Emergency", "EMERGENCY STOP; requesting checked OFF and IoT STOP");
}

void fenceCamera()
{
    uint32_t fence;
    do { fence = esp_random(); } while (!fence);
    cameraSession.fence(fence);
}

bool configurationOpen()
{
    return nextion.connected() && nextion.page() == Nextion::CONFIG;
}

void serviceStartupPage()
{
    if (!homeOnStartup || !nextion.connected()) return;
    if (nextion.page() == Nextion::HOME) homeOnStartup = false;
    else nextion.configurationPage(Nextion::HOME);
}

void requestConfigurationPage(const Nextion::Event& event)
{
    const bool enter = event.type == Nextion::CONFIG_ENTER;
    if (nextion.page() != (enter ? Nextion::HOME : Nextion::CONFIG)) {
        nextion.ack(event, Nextion::INVALID_ARGUMENT);
        return;
    }
    if (nextion.ack(event))
        nextion.configurationPage(enter ? Nextion::CONFIG : Nextion::HOME);
}

void publishStatus()
{
    if (!nextion.connected()) return;
    bool connected = bluetooth.connected();
    const bool cancelling = cancellation != Cancellation::None;
    bool busy = stopRequested || cancelling || manual.busy();
    auto state = Nextion::FREE_UNAVAILABLE;
    const char* text = systemText;
    uint8_t mask = 0;
    uint8_t motorMask = 0;
    uint8_t instrumentFlags = (manual.armed() ? 2 : 0) | (manual.selectedSpindle() << 4);
    bool joystick = false;

    if (errorLatched || !hardwareReady) state = Nextion::FREE_ERROR;
    else if (busy) state = Nextion::FREE_BUSY;
    else if (mode == Mode::MANUAL) {
        state = Nextion::FREE_READY;
        text = connected ? "Manual ready." : "Manual ready. Bluetooth unavailable.";
        if (nextion.page() == Nextion::ARDUINO) text = "Arduino backend unavailable.";
        else if (nextion.page() == Nextion::VISC) text = manual.instrumentStatus();
        else if (manualText && connected) text = manualText;
        for (uint8_t action = 1; action <= 7; ++action)
            if (manual.available(freeAction(action))) mask |= 1U << (action - 1);
        const bool localMotionAllowed = arduinoOutputsIdle();
        joystick = localMotionAllowed && manual.joystickAvailable() && !actionPending && !stopReplyPending &&
                   nextion.page() == Nextion::FREE && nextion.manualContext();
        if (localMotionAllowed && !actionPending && !stopReplyPending) {
            if (manual.available(Manual::Action::ARM)) instrumentFlags |= 1;
            if (manual.available(Manual::Action::CAL_AIR)) motorMask |= 0x08;
            if (manual.available(Manual::Action::CAL_LIQUID)) motorMask |= 0x80;
            for (unsigned motor = 1; motor <= 3; ++motor) {
                if (manual.available(Manual::motorAction(motor, manual.motorControlState(motor) == Manual::MOTOR_OFF)))
                    motorMask |= 1U << (motor - 1);
                if (manual.available(Manual::measureAction(motor))) motorMask |= 1U << (motor + 3);
            }
        }
    }

    if (mode == Mode::MANUAL && manual.busy()) {
        switch (manual.currentAction()) {
        case Manual::Action::MEASURE: case Manual::Action::MEASURE1:
        case Manual::Action::MEASURE2: case Manual::Action::MEASURE3:
            text=manual.instrumentStatus(); break;
        case Manual::Action::MOTOR1ON: case Manual::Action::MOTOR1OFF:
        case Manual::Action::MOTOR2ON: case Manual::Action::MOTOR2OFF:
        case Manual::Action::MOTOR3ON: case Manual::Action::MOTOR3OFF:
            text = "Waiting for motor confirmation..."; break;
        case Manual::Action::ARM: text = "Arming. Checking outputs..."; break;
        default: text = manual.instrumentStatus(); break;
        }
    }

    if (emergency.active) {
        text = emergency.status;
        busy = manual.stopping() || emergency.ticket != 0;
        state = emergency.readySince >= 0 ? Nextion::FREE_READY : Nextion::FREE_ERROR;
    } else if (cancelling) text = "Stopping...";
    else if (espNow.extensionEmergencyLatched()) { text = "Emergency active"; state = Nextion::FREE_ERROR; }
    else if (modeCancelled) text = systemText;

    Nextion::Status status;
    status.mode = uint8_t(mode);
    status.runState = (stopRequested || cancelling) ? 4 : (errorLatched ? 6 : (busy ? 2 : 0));
    if (emergency.active) status.runState = state == Nextion::FREE_READY ? 0 : busy ? 4 : 6;
    status.busy = busy;
    status.allowMode = canSelectMode();
    status.uiMask = status.allowMode ? Nextion::AUTOMATIC_MODE : 0;
    if (mode == Mode::AUTOMATIC && nextion.page() == Nextion::AUTO) {
        const bool interlock = autoSequence.strategy() == Automatic::Strategy::Interlock;
        const auto inputs = automaticInputs(esp_timer_get_time());
        const int selected = selectedAutomaticSlot();
        char slots[4] = {'-', '-', '-', '-'};
        for (unsigned i=0; i<autoSequence.count(); ++i) {
            const auto& r = *autoSequence.slot(i);
            slots[i] = r.side == Automatic::Side::Left ? (r.reserved ? 'l' : 'L') : (r.reserved ? 'r' : 'R');
        }
        const bool owned = autoSequence.owner() == Automatic::Owner::Nextion;
        status.allowAuto = inputs.compatible && inputs.healthy && (owned || inputs.reconciled);
        status.busy = status.busy || autoSequence.busy();
        const bool acceptSide = owned && interlock ? selected >= 0 || autoSequence.count() < 4 : !autoSequence.busy();
        if (status.allowAuto && acceptSide) status.uiMask |= Nextion::AUTO_LEFT | Nextion::AUTO_RIGHT;
        const char* message = modeCancelled ? "STOPPED" : autoSequence.faulted() ? autoSequence.status() :
            !inputs.compatible ? "PLC contract pending" : !inputs.healthy ? "Verify machine links" :
            !owned && !inputs.reconciled ? "Reconcile machine" : owned ? autoSequence.status() : "READY";
        nextion.setAutomaticView(message, interlock, slots, selected);
    }
    nextion.setStatus(status);
    nextion.setFreeStatus(connected, state, text, mask, joystick);
    nextion.setMotorStatus(manual.motorControlState(1), manual.motorControlState(2),
                          manual.motorControlState(3), motorMask, instrumentFlags);
}

void selectMode(const Nextion::Event& event)
{
    if (requireModePage && nextion.page() != Nextion::MODES) {
        ESP_LOGW("Nextion", "Mode %u rejected, selector page not confirmed", unsigned(event.argument));
        nextion.ack(event, Nextion::BUSY);
        return;
    }
    const bool free = event.type == Nextion::FREE_MODE_REQUEST && event.argument == 3;
    const bool automatic = event.type == Nextion::MODE_REQUEST && event.argument == 2;
    const bool remote = event.type == Nextion::MODE_REQUEST && event.argument == 4 && nextion.page() == Nextion::MODES;
    const bool usb = event.type == Nextion::MODE_REQUEST && event.argument == 5 && nextion.page() == Nextion::MODES;
    if (!free && !automatic && !remote && !usb) { nextion.ack(event, Nextion::NOT_CONFIGURED); return; }
    Mode requested = usb ? Mode::LABVIEW : remote ? Mode::REMOTE : automatic ? Mode::AUTOMATIC : Mode::MANUAL;
    if (requested == mode && !errorLatched && !stopRequested) { nextion.ack(event); return; }
    if (const char* reason = modeEntryBlock()) {
        ESP_LOGW("Nextion", "Mode %u rejected, %s", unsigned(event.argument), reason);
        nextion.ack(event, Nextion::BUSY);
        return;
    }
    if (usb && !labview::begin()) {
        nextion.ack(event, Nextion::LINK_ERROR);
        return;
    }
    if (!nextion.ack(event)) {
        if (usb) labview::end();
        return;
    }
    requireModePage = false;

    if (usb) {
        labViewOpen=true; labViewStopReason=nullptr; labViewStopEvent=false;
        labViewPageGeneration=nextion.labViewDepartures();
        labViewEntryAt=esp_timer_get_time();
    }
    if ((free || usb) && !manual.setEnabled(true,usb)) {
        if (usb) { labview::end(); labViewOpen=false; }
        stopSystem("Manual could not be enabled.", true);
        return;
    }
    mode = requested;
    if (automatic) { autoEntryAt = esp_timer_get_time(); autoDepartures = nextion.autoDepartures(); autoSelection = 0; }
    if (usb) nextion.manualPage(Nextion::LABVIEW);
    if (remote) {
        remoteEntryAt = esp_timer_get_time();
        remoteEntryDepartures = nextion.remoteDepartures();
    }
    ESP_LOGI("Nextion", "Mode %u accepted", unsigned(mode));
    manualText = nullptr;
    Nextion::Status status;
    status.mode = uint8_t(mode);
    status.runState = 0;
    if (!nextion.setStatus(status)) { stopSystem("Nextion mode publication failed.", true); return; }
    publishStatus();
}

const char* arduinoBlock()
{
    if (!hardwareReady || errorLatched) return "hardware or controller fault";
    if (stopRequested || stopReplyPending) return "STOP pending";
    if (cancellation != Cancellation::None || modeCancelled) return "cancellation pending";
    if (iotStopUnconfirmed) return "IoT STOP unconfirmed";
    if (emergency.active || espNow.extensionEmergencyLatched()) return "emergency latched";
    if (actionPending || manual.busy() || manual.motorRunning()) return "Manual instrument busy";
    if (!nextion.manualContext() || nextion.page() != Nextion::ARDUINO) return "Arduino page context unavailable";
    return nullptr;
}

bool arduinoAllowed() { return arduinoBlock() == nullptr; }

void cancelStationMove([[maybe_unused]] const char* reason)
{
    if (!stationMoving) return;
    nemaX.stop();
    stationMoving = false;
    ESP_LOGW("NEMA X", "NEMA_NEXT cancelled id=%" PRIu32 " generation=%" PRIu32 " STEP=%" PRIu32 ": %s",
             stationEventId, stationGeneration, nemaX.movePulseCount(), reason);
}

const char* stationBlock()
{
    if (mode != Mode::MANUAL || !arduinoPresent || nextion.page() != Nextion::ARDUINO)
        return "Manual / Arduino required";
    if (!espNow.extensionConnected()) return "IoT offline";
    if (cameraTransaction.switching()) return "radio changing channel";
    const auto stopped = espNow.extensionStopped();
    if (!stopped.valid) return "STOPPED state unavailable or stale";
    if (stopped.high) return "IoT disarmed";
    if (!nextion.connected()) return "Nextion offline";
    if (const auto* reason = arduinoBlock()) return reason;
    if (manual.state() != Manual::State::IDLE) return "Manual instrument not idle";
    if (manual.remoteStopUnconfirmed()) return "Viscometer STOP unconfirmed";
    if (nemaY.isMoving()) return "Y axis moving";
    if (nemaY.travelStatus().fault) return "Y axis fault";
    return nullptr;
}

void logStationRejection([[maybe_unused]] uint32_t id, uint32_t generation, const char* reason, int64_t now)
{
    static uint32_t lastGeneration{};
    static const char* lastReason{};
    static int64_t lastAt{};
    if (generation == lastGeneration && lastReason == reason && now - lastAt < 1000000) return;
    lastGeneration = generation;
    lastReason = reason;
    lastAt = now;
    ESP_LOGW("NEMA X", "NEMA_NEXT rejected id=%" PRIu32 " generation=%" PRIu32 ": %s", id, generation, reason);
}

void serviceStationMove()
{
    const auto now = esp_timer_get_time();
    const auto deadline = now + JOYSTICK_TIMEOUT_MS * 1000LL;
    const auto generation = espNow.extensionGeneration();
    const bool wasMoving = stationMoving;
    if (stationMoving) {
        const char* block = stationBlock();
        if (block || generation != stationGeneration)
            cancelStationMove(block ? block : "IoT session changed");
        else if (nemaX.refreshMoveDeadline(deadline)) stationDeadline = deadline;
        else {
            if (nemaX.moveCompleted()) {
                stationMoving = false;
                ESP_LOGI("NEMA X", "NEMA_NEXT complete id=%" PRIu32 " generation=%" PRIu32 " STEP=%" PRIu32,
                         stationEventId, stationGeneration, nemaX.movePulseCount());
            } else if (nemaX.travelStatus().fault) cancelStationMove("X driver fault");
            else if (esp_timer_get_time() >= stationDeadline) cancelStationMove("motion watchdog expired");
            else cancelStationMove("motion interrupted");
        }
    }

    extension::Input input;
    int64_t receivedAt;
    uint32_t cause, id;
    while (espNow.readExtensionEvent(input, &receivedAt, &cause, &id)) {
        if (emergency.active && input == extension::Input::ResetInitial)
            ESP_LOGI("Emergency", "RESET_INITIAL received; ARM and station reconciliation still required");
        if (autoSequence.owner() != Automatic::Owner::None) {
            autoHardware.event(input,receivedAt,cause,now,id);
            if (autoSequence.faulted()) stopLabView(autoSequence.status());
            continue;
        }
        if (input != extension::Input::NemaNext) continue;
        const char* block = cause ? "previous Automatic grant" : stationBlock();
        if (!block && receivedAt < arduinoPageSince) block = "preceded Arduino page";
        if (!block && (stationMoving || wasMoving || nemaX.isMoving())) block = "axis busy";
        if (!block && !nemaX.moveSteps(NEMA_X_STATION_PULSES, NEMA_X_STATION_DIR * NEMA_X_MAX_SPEED, deadline))
            block = "axis unavailable";
        if (block) {
            logStationRejection(id, generation, block, now);
        } else {
            stationMoving = true;
            stationGeneration = generation;
            stationEventId = id;
            stationDeadline = deadline;
            ESP_LOGI("NEMA X", "NEMA_NEXT start id=%" PRIu32 " generation=%" PRIu32 " dir=%d pulses=%d rate=%d/s",
                     id, generation, NEMA_X_STATION_DIR, NEMA_X_STATION_PULSES, NEMA_X_MAX_SPEED);
        }
    }
}

bool arduinoSend(ArduinoWork work, Output output, bool high)
{
    const uint32_t id = work == ArduinoWork::Arm ? espNow.clearExtensionStop() :
        espNow.setExtensionOutput(output, high);
    if (!id) return false;
    arduinoOwned = true;
    arduino = {work, output, high, id, esp_timer_get_time()};
    arduinoText = "Requested";
    return true;
}

bool sendButton(Output signal, bool high)
{
    const auto id = espNow.setExtensionRequest(signal, high, high ? requestButton.evidenceAt : 0);
    if (!id) return false;
    requestButton.signal = signal;
    requestButton.high = high;
    requestButton.id = id;
    requestButton.sentAt = esp_timer_get_time();
    requestButton.confirmed = false;
    arduinoOwned = true;
    arduinoText = high ? "Press requested" : "Release requested";
    return true;
}

void stopButton(Output signal)
{
    if (requestButton.held == signal) requestButton.held = Output::Count;
    if (requestButton.signal != signal || !requestButton.high) return;
    if (!sendButton(signal, false)) {
        requestButton = {};
        iotStopUnconfirmed = true;
        espNow.stopExtension();
        arduinoText = "Release unconfirmed. Press STOP";
    }
}

bool arduinoTouch(const Nextion::Event& event)
{
    const unsigned action = event.argument;
    if (action < 1 || action > 6) return false;
    const Output side = action % 2 ? Output::LeftRequest : Output::RightRequest;
    if (action >= 5) { stopButton(side); return true; }

    const int64_t now = esp_timer_get_time();
    const uint32_t age = uint32_t(now / 1000) - event.evidenceMs;
    const auto stopped = espNow.extensionStopped();
    if (!arduinoPresent || mode != Mode::MANUAL || !arduinoAllowed() || !espNow.extensionConnected() ||
        !stopped.valid || stopped.high || age >= ARDUINO_TOUCH_MAX_AGE_MS || arduino.work != ArduinoWork::None)
        return false;
    const int64_t evidence = (now / 1000 - age) * 1000;
    if (action >= 3) {
        if (requestButton.held != side) return false;
        if (now - requestButton.evidenceAt >= ARDUINO_TOUCH_MAX_AGE_MS * 1000LL) { stopButton(side); return false; }
        if (evidence <= requestButton.evidenceAt) return true;
        requestButton.evidenceAt = evidence;
        if (requestButton.high && !espNow.renewExtensionRequest(side, evidence)) { stopButton(side); return false; }
        return true;
    }

    if (requestButton.held != Output::Count || requestButton.high) return false;
    const auto own = espNow.getExtensionOutput(side);
    const auto other = espNow.getExtensionOutput(side == Output::LeftRequest ? Output::RightRequest : Output::LeftRequest);
    if (!own.valid || !other.valid || (requestButton.signal == Output::Count && (own.high || other.high))) return false;
    requestButton.held = side;
    requestButton.evidenceAt = evidence;
    if (requestButton.signal != Output::Count || sendButton(side, true)) return true;
    requestButton.held = Output::Count;
    return false;
}

void serviceButton(bool permitted, uint32_t id, channel::ExtensionResult result)
{
    auto& button = requestButton;
    if (button.signal == Output::Count) return;
    const auto now = esp_timer_get_time();
    if (button.held != Output::Count && (!permitted || now - button.evidenceAt >= ARDUINO_TOUCH_MAX_AGE_MS * 1000LL))
        stopButton(button.held);
    if (button.signal == Output::Count) return;
    const auto sample = espNow.getExtensionOutput(button.signal);
    const bool matched = id && id == button.id;
    const bool failed = (matched && result != channel::ExtensionResult::Ok) ||
        (!button.confirmed && now - button.sentAt >= ARDUINO_PANEL_CONFIRM_US);
    if (failed) {
        if (button.high) stopButton(button.signal);
        else {
            button = {};
            iotStopUnconfirmed = true;
            espNow.stopExtension();
            arduinoText = "Release unconfirmed. Press STOP";
        }
        return;
    }
    if (matched) button.id = 0;
    if (button.confirmed && (!sample.valid || !sample.high)) { stopButton(button.signal); return; }
    if (button.id || button.confirmed || !sample.valid || sample.receivedAt < button.sentAt || sample.high != button.high) return;
    if (button.high) {
        button.confirmed = true;
        arduinoText = "Request ON confirmed";
    } else {
        const auto next = button.held;
        button.signal = Output::Count;
        arduinoText = "Request OFF confirmed";
        if (next != Output::Count) {
            const auto other = espNow.getExtensionOutput(next == Output::LeftRequest ? Output::RightRequest : Output::LeftRequest);
            const auto own = espNow.getExtensionOutput(next);
            if (!permitted || !own.valid || own.high || !other.valid || other.high || !sendButton(next, true))
                button.held = Output::Count;
        }
    }
}

bool arduinoAction(unsigned action)
{
    const auto stopped = espNow.extensionStopped();
    if (!espNow.extensionConnected() || !stopped.valid) {
        arduinoText = "IoT state unavailable";
        return false;
    }
    if (action < 3 || !arduinoAllowed() || arduino.work != ArduinoWork::None || requestButton.signal != Output::Count) {
        arduinoText = "Controls busy or locked";
        return false;
    }
    if (action == 13 && mode == Mode::MANUAL) {
        if (!stopped.high) {
            arduinoText = "IoT already armed";
            return true;
        }
        if (arduinoSend(ArduinoWork::Arm, Output::Fan, false)) return true;
    } else if (action >= 1 && action <= 12 && mode == Mode::MANUAL) {
        if (stopped.high || espNow.extensionEmergencyLatched()) {
            arduinoText = "Press ARM to enable outputs";
            return false;
        }
        if (action >= 7 && action <= 9) {
            const auto category = servoButtons[action - 7];
            const auto id = espNow.selectClassification(category);
            if (!id) { arduinoText = "Servo request unavailable"; return false; }
            arduinoOwned = true;
            arduino = {ArduinoWork::Classify, Output::Count, false, id, esp_timer_get_time(), category};
            arduinoText = "Servo target requested";
            return true;
        }
        const auto output = arduinoOutputs[action - 1];
        const auto state = espNow.getExtensionOutput(output);
        if (!state.valid) {
            arduinoText = "Output state unknown";
            return false;
        }
        if (arduinoSend(ArduinoWork::Output, output, !state.high)) return true;
    }
    arduinoText = "Request rejected or busy";
    return false;
}

void serviceArduinoPanel()
{
    if (emergency.active) {
        if (nextion.page() == Nextion::ARDUINO)
            nextion.setArduinoView(true, 0, 0, 0, espNow.extensionConnected() ? "IoT connected" : "IoT offline", emergency.status);
        return;
    }
    const bool connected = espNow.extensionConnected();
    const auto generation = espNow.extensionGeneration();
    if (generation != arduinoGeneration || !connected) {
        arduinoGeneration = generation;
        requestButton = {};
        nextion.enableArduinoTouch(false);
        cancelArduinoWork();
        arduinoText = connected ? "Press ARM to enable outputs" : "IoT disconnected";
    }
    const bool visible = arduinoPresent && nextion.page() == Nextion::ARDUINO;

    const auto stopped = espNow.extensionStopped();
    const bool armed = stopped.valid && !stopped.high && !espNow.extensionEmergencyLatched();
    const bool permitted = arduinoAllowed();
    const bool touchAllowed = visible && mode == Mode::MANUAL && connected && armed && permitted;
    nextion.enableArduinoTouch(touchAllowed);
    if (!visible && arduino.work != ArduinoWork::Classify && requestButton.signal == Output::Count) return;
    uint32_t id = 0;
    channel::ExtensionResult result{};
    if (!cancellationIoT) espNow.readExtensionResult(id, result);
    serviceButton(touchAllowed, id, result);
    if (arduino.id && id == arduino.id) {
        if (result == channel::ExtensionResult::Ok) {
            arduino.id = 0;
        } else {
            const bool servo = arduino.work == ArduinoWork::Classify;
            const bool uncertain = result != channel::ExtensionResult::Unconfigured && result != channel::ExtensionResult::Denied &&
                                   result != channel::ExtensionResult::Unsupported;
            if (uncertain) {
                espNow.stopExtension();
                cancelArduinoWork();
            } else arduino = {};
            arduinoText = result == channel::ExtensionResult::Unconfigured ? "Servo setup required" :
                servo && result == channel::ExtensionResult::GpioError ? "Servo PWM fault" :
                uncertain ? "Command unconfirmed" : "IoT rejected command";
        }
    }

    const auto now = esp_timer_get_time();
    if (arduino.work != ArduinoWork::None && now - arduino.at >= ARDUINO_PANEL_CONFIRM_US) {
        espNow.stopExtension();
        cancelArduinoWork();
        arduinoText = "Output confirmation timed out";
    }

    if (arduino.work != ArduinoWork::None && arduino.id == 0) {
        const auto pending = arduino;
        if (pending.work == ArduinoWork::Classify) {
            const auto sample = espNow.extensionClassification();
            if (armed && sample.receivedAt >= pending.at && sample.value == pending.category) {
                arduino = {};
                arduinoText = "Servo targets applied";
            }
        } else {
            const auto sample = pending.work == ArduinoWork::Arm ? stopped : espNow.getExtensionOutput(pending.output);
            if (sample.valid && sample.receivedAt >= pending.at && sample.high == pending.high) {
                arduino = {};
                arduinoText = pending.work == ArduinoWork::Arm ? "IoT armed" :
                    (pending.output == Output::LeftRequest || pending.output == Output::RightRequest)
                        ? (pending.high ? "Request ON confirmed" : "Request OFF confirmed")
                        : (pending.high ? "Confirmed ON" : "Confirmed OFF");
            }
        }
    }

    if (!visible) return;
    const auto selected = espNow.extensionClassification().value;
    uint16_t known = 0, high = 0, requested = 0;
    for (unsigned i = 0; i < 12; ++i) {
        const unsigned bit = 1u << i;
        if (arduinoOutputs[i] == Output::Count) {
            const auto category = servoButtons[i - 6];
            if (arduino.work == ArduinoWork::Classify) {
                if (arduino.category == category) requested |= bit;
            } else if (selected == Classification::None || (armed && selected != Classification::Unknown)) {
                known |= bit;
                if (selected == category) high |= bit;
            }
        } else {
            const auto sample = espNow.getExtensionOutput(arduinoOutputs[i]);
            if (i < 2 && requestButton.signal == arduinoOutputs[i] && !requestButton.confirmed) {
                requested |= bit;
                continue;
            }
            if (i < 2 && (iotStopUnconfirmed || (sample.high &&
                (requestButton.signal != arduinoOutputs[i] || !requestButton.confirmed)))) continue;
            if (sample.valid) {
                known |= bit;
                if (sample.high) high |= bit;
            }
            if (arduino.work == ArduinoWork::Output && arduino.output == arduinoOutputs[i]) requested |= bit;
        }
    }
    nextion.setArduinoView(true, known, high & known, requested,
        !connected ? "IoT OFFLINE" : !stopped.valid ? "IoT SYNC" :
        !permitted || (mode != Mode::MANUAL && !espNow.extensionEmergencyLatched()) ? "IoT LOCKED" :
        armed ? "IoT READY" : "IoT STOPPED", arduinoText);
}

void leaveArduinoPanel()
{
    cancelStationMove("left Arduino page");
    if (!arduinoPresent) return;
    arduinoPresent = false;
    nextion.enableArduinoTouch(false);
    requestButton.held = Output::Count;
    if (requestButton.high) stopButton(requestButton.signal);
    if (arduino.work != ArduinoWork::Classify) cancelArduinoWork();
    nextion.setArduinoView(false, 0, 0, 0, "", "");
}

void stopLabView(const char* reason, const Nextion::Event* event)
{
    nemaX.stop(); nemaY.stop();
    cancelAutomatic(reason);
    if (cancellation != Cancellation::None || (modeCancelled && labViewStopReason && !event)) {
        if (event) nextion.ack(*event,Nextion::BUSY);
        return;
    }
    const bool checkInstrument = bluetooth.connected() || viscometerOwned || labview::ownsInstrument() || manual.armed() ||
                                 manual.motorRunning() || manual.remoteStopUnconfirmed();
    const bool checkIo = espNow.extensionConnected() || arduinoOwned || labview::ownsExtension() || iotStopUnconfirmed;
    labViewStopReason=reason;
    if (mode == Mode::LABVIEW) nextion.labViewStatus(reason);
    if (labViewOpen) { labview::end(reason); labViewOpen=false; }
    requireModePage=modeCancelled=true;
    cancellation=Cancellation::Mode;
    cancellationAt=esp_timer_get_time();
    cancellationViscometer=checkInstrument;
    cancellationIoT=checkIo;
    cancellationIoTId=0; cancellationIoTAck=false;
    manual.stop(checkInstrument,true);
    if (checkInstrument) viscometerOwned=true;
    if (checkIo) {
        iotStopUnconfirmed=true;
        cancellationIoTId=espNow.stopExtension();
    }
    // STOP always executes, including when the display can no longer acknowledge it.
    labViewStopEvent=event && nextion.ack(*event);
    if (labViewStopEvent) cancellationEvent=*event;
}

bool requestCancellation(const Nextion::Event& event)
{
    const auto page = nextion.page();
    if (((mode == Mode::LABVIEW && page == Nextion::LABVIEW) ||
         (mode == Mode::AUTOMATIC && page == Nextion::AUTO && autoEngaged)) && event.argument == page) {
        stopLabView("STOPPED",&event);
        return true;
    }
    if (mode == Mode::REMOTE && page == Nextion::REMOTE && event.argument == page) {
        nemaX.stop(); nemaY.stop();
        mode=Mode::IDLE; requireModePage=true; systemText="Select a mode";
        if (nextion.ack(event)) nextion.complete(event,Nextion::OK);
        nextion.manualPage(Nextion::MODES);
        return true;
    }
    const bool manualPage = mode == Mode::MANUAL &&
        (page == Nextion::FREE || page == Nextion::VISC || page == Nextion::ARDUINO);
    if (event.argument != page || (!manualPage && !(mode == Mode::AUTOMATIC && page == Nextion::AUTO))) {
        nextion.ack(event, Nextion::INVALID_ARGUMENT);
        return false;
    }

    cancelStationMove("local STOP");
    if (cancellation != Cancellation::None || stopRequested || espNow.extensionEmergencyLatched()) {
        nextion.ack(event, Nextion::BUSY);
        return true;
    }
    // The Arduino STOP also fences queued station requests if the screen ACK has expired.
    if (!nextion.ack(event) && page != Nextion::ARDUINO && page != Nextion::AUTO) return true;

    cancellationEvent = event;
    cancellationAt = esp_timer_get_time();
    cancellation = page == Nextion::VISC ? Cancellation::Viscometer :
                   page == Nextion::ARDUINO ? Cancellation::Arduino : Cancellation::Mode;
    const bool releaseMode = cancellation == Cancellation::Mode;
    if (releaseMode) {
        modeCancelled = true;
        nemaX.stop();
        nemaY.stop();
    }

    cancellationViscometer = (releaseMode || cancellation == Cancellation::Viscometer) &&
        (viscometerOwned || manual.remoteStopUnconfirmed() || manual.motorRunning() ||
         (cancellation == Cancellation::Viscometer && bluetooth.connected()));
    if (releaseMode || cancellation == Cancellation::Viscometer) {
        actionPending = false;
        manual.stop(cancellationViscometer, true);
        if (cancellationViscometer) manualText = "Stopping...";
    }

    cancellationIoT = cancellation == Cancellation::Arduino ||
                      (releaseMode && (arduinoOwned || iotStopUnconfirmed));
    cancellationIoTId = 0;
    cancellationIoTAck = false;
    if (cancellationIoT) {
        requestButton = {};
        nextion.enableArduinoTouch(false);
        cancelArduinoWork();
        iotStopUnconfirmed = true;
        cancellationIoTId = espNow.stopExtension();
        arduinoText = "Stopping...";
    }
    return true;
}

bool instrumentSafe()
{
    if (!emergency.instrument) return true;
    return manual.remoteStoppedIn(bluetooth.session()) && !manual.remoteStopUnconfirmed() && !manual.stopping() &&
        manual.motorState(1) == Manual::MOTOR_OFF && manual.motorState(2) == Manual::MOTOR_OFF &&
        manual.motorState(3) == Manual::MOTOR_OFF;
}

const char* emergencyBlock()
{
    if (!hardwareReady || errorLatched) return "FAULT: Central hardware";
    if (nemaY.travelStatus().fault) return "FAULT: Y axis";
    if (nemaX.travelStatus().fault) return "FAULT: X axis";
    if (!nextion.connected()) return "FAULT: Nextion offline";
    if (!espNow.extensionConnected()) return "FAULT: IoT offline";
    const auto physical = espNow.getExtensionInput(extension::Input::EmergencyStop);
    if (!physical.valid) return "FAULT: STOP input unknown";
    if (physical.high) return "EMERGENCY STOP";
    if (!espNow.extensionResumeSeen()) return "RECOVERING: await RESUME";
    if (emergency.instrument && !bluetooth.connected()) return "FAULT: Viscometer offline";
    if (!instrumentSafe()) return manual.stopping() ? "RECOVERING: checking OFF" : "FAULT: Viscometer OFF";
    if (nemaX.isMoving() || nemaY.isMoving()) return "FAULT: axis moving";
    for (unsigned i = 0; i < extension::outputCount; ++i) {
        const auto sample = espNow.getExtensionOutput(Output(i));
        if (!sample.valid) return "FAULT: IoT output unknown";
        if (sample.high) return "FAULT: IoT output HIGH";
    }
    return nullptr;
}

void serviceEmergency()
{
    const auto now = esp_timer_get_time();
    const bool connected = espNow.extensionConnected();
    const auto generation = espNow.extensionGeneration();
    if (generation != emergency.generation || !connected) {
        emergency.generation = generation;
        emergency.ticket = 0;
        emergency.acknowledged = emergency.arming = false;
        emergency.issued = now - ARDUINO_PANEL_CONFIRM_US;
        emergency.readySince = -1;
    }
    if (!emergency.instrument && bluetooth.connected()) {
        emergency.instrument = true;
        emergency.retryOffAt = now;
    }
    if (emergency.instrument && bluetooth.connected() && !manual.stopping() && !instrumentSafe() && now >= emergency.retryOffAt) {
        manual.stop(true, true);
        emergency.retryOffAt = now + ARDUINO_PANEL_CONFIRM_US;
    }
    uint32_t id;
    channel::ExtensionResult reply;
    if (espNow.readExtensionResult(id, reply) && id == emergency.ticket) {
        emergency.ticket = 0;
        emergency.acknowledged = reply == channel::ExtensionResult::Ok;
        if (!emergency.acknowledged) {
            emergency.stopFailed = true;
            emergency.arming = false;
        }
    }
    const auto stopped = espNow.extensionStopped();
    const bool confirmed = emergency.acknowledged && stopped.valid &&
        stopped.receivedAt >= emergency.issued && stopped.high != emergency.arming;
    if (stopReplyPending) {
        const bool checked = !emergency.arming && confirmed && instrumentSafe();
        if (checked || uint32_t(now / 1000) - stopEvent.receivedMs >= ARDUINO_PANEL_CONFIRM_US / 1000) {
            nextion.complete(stopEvent, checked ? Nextion::OK : Nextion::LINK_ERROR);
            stopReplyPending = false;
        }
    }
    const char* block = emergencyBlock();
    if (emergency.arming && (block || nextion.page() != Nextion::ARDUINO || !nextion.manualContext())) {
        emergency.ticket = 0;
        emergency.acknowledged = emergency.arming = false;
        emergency.issued = now - ARDUINO_PANEL_CONFIRM_US;
    } else if (emergency.arming && confirmed && manual.reset() && espNow.finishEmergencyRecovery()) {
        emergency = {};
        viscometerOwned = arduinoOwned = iotStopUnconfirmed = arduinoPresent = false;
        systemText = arduinoText = "READY";
        nextion.setArduinoView(false, 0, 0, 0, "", "");
        nextion.manualPage(Nextion::MODES);
        ESP_LOGI("Emergency", "READY: operator ARM confirmed; previous operations cancelled");
        return;
    }
    if (connected && (!confirmed || emergency.arming) && now - emergency.issued >= ARDUINO_PANEL_CONFIRM_US) {
        emergency.stopFailed = true;
        emergency.arming = emergency.acknowledged = false; // Retry STOP only. ARM requires a new touch.
        emergency.ticket = espNow.stopExtension();
        emergency.issued = now;
    }
    const bool ready = !block && confirmed && !emergency.arming;
    if (ready && emergency.readySince < 0) {
        emergency.readySince = now;
        emergency.showPanel = true;
    } else if (!ready) emergency.readySince = -1;
    const char* message = block ? block : ready ? "READY TO ARM" :
        emergency.arming ? "RECOVERING: checking ARM" :
        emergency.ticket && !emergency.stopFailed ? "RECOVERING: checking STOP" : "FAULT: IoT STOP unconfirmed";
    if (std::strcmp(message, emergency.status)) ESP_LOGI("Emergency", "%s", message);
    emergency.status = systemText = message;
    if (emergency.showPanel && nextion.connected() && !homeOnStartup) {
        if (nextion.page() != Nextion::ARDUINO || !nextion.manualContext()) nextion.manualPage(Nextion::ARDUINO);
        emergency.showPanel = false;
    }
}

void serviceCancellation()
{
    if (emergency.active) { serviceEmergency(); return; }
    if (cancellation == Cancellation::None) return;
    if (cancellationIoT && cancellationIoTId) {
        uint32_t id;
        channel::ExtensionResult reply;
        if (espNow.readExtensionResult(id, reply) && id == cancellationIoTId) {
            cancellationIoTId = 0;
            cancellationIoTAck = reply == channel::ExtensionResult::Ok;
        }
    }

    const auto stopped = espNow.extensionStopped();
    const bool iotConfirmed = !cancellationIoT ||
        (cancellationIoTAck && stopped.valid && stopped.high && stopped.receivedAt >= cancellationAt);
    const bool iotWaiting = !iotConfirmed && (cancellationIoTId || cancellationIoTAck) &&
        espNow.extensionConnected() && esp_timer_get_time() - cancellationAt < ARDUINO_PANEL_CONFIRM_US;
    if (iotWaiting || (cancellationViscometer && manual.stopping())) return;

    const bool emergency = espNow.extensionEmergencyLatched() || stopRequested;
    // After a LabVIEW emergency a verified stop releases the mode. The independent
    // emergency latch still prohibits selection/arming until the established recovery.
    const bool mayExit = !emergency || (mode==Mode::LABVIEW && labViewStopReason && !stopRequested);
    bool confirmed = mayExit && iotConfirmed && (!cancellationViscometer || !manual.remoteStopUnconfirmed());
    if (cancellationIoT) {
        iotStopUnconfirmed = !iotConfirmed;
        if (iotConfirmed) arduinoOwned = false;
        arduinoText = emergency ? "Emergency active" : iotConfirmed ? "Disarmed. Press ARM" : "Stop not confirmed";
    }
    if (cancellationViscometer && !manual.remoteStopUnconfirmed()) viscometerOwned = false;

    const auto completed = cancellation;
    const auto event = cancellationEvent;
    cancellation = Cancellation::None;
    cancellationIoT = false;
    if (completed == Cancellation::Viscometer) {
        confirmed = confirmed && manual.reset() && manual.setEnabled(true);
        manualText = emergency ? "Emergency active" : confirmed ? "Stopped" : "Stop not confirmed. Retry STOP.";
    } else if (completed == Cancellation::Mode) {
        confirmed = confirmed && manual.reset();
        systemText = emergency ? "Emergency active" : confirmed ? "Stopped" : "Stop not confirmed. Retry STOP.";
        if (confirmed) {
            modeCancelled = false;
            mode = Mode::IDLE;
            requireModePage = true;
        }
    }

    if (labViewStopReason) {
        if (labViewStopEvent) nextion.complete(event, confirmed ? Nextion::OK : Nextion::LINK_ERROR);
        labViewStopEvent=false;
        if (labViewOpen || nextion.page() == Nextion::LABVIEW)
            nextion.labViewStatus(confirmed ? labViewStopReason : "STOP UNCONFIRMED");
        if (confirmed) labViewStopReason=nullptr;
    } else nextion.complete(event, confirmed ? Nextion::OK : Nextion::LINK_ERROR);
    if (completed == Cancellation::Mode && confirmed) nextion.manualPage(Nextion::MODES);
}

void dispatchNextion(const Nextion::Event& event)
{
    if (event.type == Nextion::CONFIG_ENTER || event.type == Nextion::CONFIG_EXIT) {
        requestConfigurationPage(event);
        return;
    }
    if (emergency.active) {
        if (event.type == Nextion::LINK_READY || (event.type == Nextion::PAGE_CHANGED && event.argument == Nextion::MODES))
            emergency.showPanel = true;
        if (event.type == Nextion::STOP || event.type == Nextion::CONTEXT_STOP) {
            emergencyStop();
            stopReplyPending = nextion.ack(event);
            stopEvent = event;
            return;
        }
        if (event.type == Nextion::ARDUINO_ACTION && event.argument == 13) {
            const auto stopped = espNow.extensionStopped();
            const bool ready = emergency.readySince >= 0 && !stopReplyPending && !emergency.arming && emergency.acknowledged &&
                nextion.manualContext() && nextion.page() == Nextion::ARDUINO &&
                static_cast<int32_t>(event.receivedMs - uint32_t(emergency.readySince / 1000)) > 0 &&
                espNow.extensionGeneration() == emergency.generation && stopped.valid && stopped.high &&
                !emergencyBlock();
            if (!ready) { nextion.ack(event, Nextion::BUSY); return; }
            if (!nextion.ack(event)) return;
            emergency.ticket = espNow.armAfterEmergency();
            emergency.arming = emergency.ticket != 0;
            emergency.acknowledged = false;
            emergency.readySince = -1;
            emergency.issued = esp_timer_get_time();
            return;
        }
    }
    switch (event.type) {
    case Nextion::MODE_REQUEST:
    case Nextion::FREE_MODE_REQUEST:
        selectMode(event);
        break;

    case Nextion::AUTO_REQUEST: {
        const auto in = automaticInputs(esp_timer_get_time());
        if (mode != Mode::AUTOMATIC || !in.compatible || !in.healthy ||
            (autoSequence.owner() == Automatic::Owner::None && !autoSequence.begin(Automatic::Owner::Nextion,in)) ||
            autoSequence.owner() != Automatic::Owner::Nextion) { nextion.ack(event,Nextion::BUSY); break; }
        autoEngaged = true;
        if (!nextion.ack(event)) break;
        bool ok = false;
        if (event.argument == 1 || event.argument == 2) {
            const auto side = event.argument == 1 ? Automatic::Side::Left : Automatic::Side::Right;
            const int selected = selectedAutomaticSlot();
            ok = selected < 0 ? autoSequence.enqueue(side) : autoSequence.replace(unsigned(selected),side);
            if (ok) autoSelection = 0;
        } else if (event.argument == 3) {
            ok = autoSequence.setStrategy(autoSequence.strategy() == Automatic::Strategy::OneCycle ?
                                          Automatic::Strategy::Interlock : Automatic::Strategy::OneCycle);
            if (ok) autoSelection = 0;
        } else if (event.argument >= 4 && event.argument <= 7) {
            const auto* r = autoSequence.slot(event.argument-4);
            ok = autoSequence.strategy() == Automatic::Strategy::Interlock && r && !r->reserved;
            if (ok) autoSelection = autoSelection == r->id ? 0 : r->id;
        }
        nextion.complete(event,ok ? Nextion::OK : Nextion::BUSY);
        break;
    }

    case Nextion::CONTEXT_STOP:
        if (requestCancellation(event)) buzzer.play(SimpleBuzzer::STOP);
        break;

    case Nextion::STOP:
        if (mode == Mode::LABVIEW || (mode == Mode::AUTOMATIC && autoEngaged)) {
            stopLabView("STOPPED",&event);
            buzzer.play(SimpleBuzzer::STOP);
            break;
        }
        if (stopRequested || stopReplyPending) {
            nextion.ack(event, Nextion::BUSY);
        } else {
            stopSystem("Waiting for remote OFF.");
            stopReplyPending = nextion.ack(event);
            stopEvent = event;
        }
        buzzer.play(SimpleBuzzer::STOP);
        break;

    case Nextion::LINK_LOST:
        leaveArduinoPanel();
        actionPending = stopReplyPending = false; // La sesion HMI anterior ya no puede recibir DONE.
        if (mode != Mode::IDLE) stopSystem("Nextion disconnected. Operation aborted.", true);
        break;

    case Nextion::LINK_READY:
    case Nextion::STATUS_REQUEST:
        publishStatus();
        break;

    case Nextion::MANUAL_NAV:
        if (!nextion.manualContext() || (nextion.page() == Nextion::FREE ?
            mode != Mode::MANUAL || (event.argument != Nextion::VISC && event.argument != Nextion::ARDUINO) :
            event.argument != Nextion::FREE)) {
            nextion.ack(event, Nextion::INVALID_ARGUMENT);
        } else if (nextion.ack(event)) {
            manual.onRelease();
            if (nextion.page() == Nextion::ARDUINO) leaveArduinoPanel();
            nextion.manualPage(Nextion::Page(event.argument));
        }
        break;

    case Nextion::ARDUINO_TOUCH: {
        const bool accepted = arduinoTouch(event);
        if (event.argument <= 2 || event.argument >= 5) {
            const bool acknowledged = nextion.ack(event, accepted ? Nextion::OK : Nextion::BUSY);
            if (accepted && !acknowledged && event.argument <= 2)
                stopButton(event.argument == 1 ? Output::LeftRequest : Output::RightRequest);
        }
        break;
    }

    case Nextion::ARDUINO_ACTION:
        if (nextion.page() != Nextion::ARDUINO || !nextion.manualContext()) {
            nextion.ack(event, Nextion::INVALID_ARGUMENT);
        } else if (event.argument == 14) {
            if (nextion.ack(event) && !arduinoPresent) {
                arduinoPageSince = esp_timer_get_time();
                arduinoPresent = true;
            }
        } else if (!arduinoPresent || !arduinoAction(event.argument)) {
            nextion.ack(event, Nextion::BUSY);
        } else if (!nextion.ack(event)) {
            stopSystem("IoT action acknowledgement failed.", true);
        }
        break;

    case Nextion::FREE_ACTION:
    case Nextion::MOTOR_SWITCH:
    case Nextion::VISC_ARM:
    case Nextion::SPINDLE:
    case Nextion::CALIBRATE:
    case Nextion::MEASURE_MOTOR: {
        using Action = Manual::Action;
        Action action = Action::NONE;
        if (event.type == Nextion::FREE_ACTION && (nextion.page() == Nextion::FREE ||
            (nextion.page() == Nextion::ARDUINO && (event.argument == 1 || event.argument == 2 ||
             event.argument == 6 || event.argument == 7)))) {
            action = freeAction(event.argument);
        } else if (nextion.page() == Nextion::VISC) {
            if (event.type == Nextion::VISC_ARM) action = Action::ARM;
            if (event.type == Nextion::CALIBRATE) {
                action = event.argument == 1 ? Action::CAL_AIR : Action::CAL_LIQUID;
                ESP_LOGI("Viscometer","%s_REQUEST seq=%u spindle=%u",event.argument==1 ? "CAL_AIR" : "CAL_LIQUID",unsigned(event.sequence),manual.selectedSpindle());
            }
            if (event.type == Nextion::MEASURE_MOTOR) action = Manual::measureAction(event.argument);
            if (event.type == Nextion::MOTOR_SWITCH && (event.x == 0 || event.x == 1))
                action = Manual::motorAction(event.argument, event.x == 1);
        }
        if (mode != Mode::MANUAL || !nextion.manualContext() || errorLatched || stopRequested || actionPending ||
            modeCancelled || cancellation != Cancellation::None || espNow.extensionEmergencyLatched() || !arduinoOutputsIdle()) {
            nextion.ack(event, Nextion::BUSY);
        } else if (event.type == Nextion::SPINDLE) {
            const bool accepted=nextion.page()==Nextion::VISC && manual.selectSpindle(event.argument);
            if (nextion.ack(event,accepted ? Nextion::OK : Nextion::BUSY) && accepted) nextion.complete(event,Nextion::OK);
        } else if (!manual.start(action)) {
            if (event.type != Nextion::FREE_ACTION) {
                const auto rejected = manual.rejection();
                manualText = rejected == Manual::Error::NOT_CONFIGURED ? "Motor channel unavailable." :
                             "Viscometer operation unavailable.";
            }
            nextion.ack(event, manualResult(manual.rejection()));
        } else if (nextion.ack(event)) {
            viscometerOwned = true;
            actionEvent = event;
            actionPending = true;
        } else stopSystem("Nextion action acknowledgement failed.", true);
        break;
    }

    case Nextion::FREE_JOYSTICK:
        if (mode == Mode::MANUAL && !errorLatched && !stopRequested && !modeCancelled &&
            cancellation == Cancellation::None && !espNow.extensionEmergencyLatched() && arduinoOutputsIdle() && !actionPending && !stopReplyPending && nextion.manualContext() && nextion.page() == Nextion::FREE)
            manual.onJoystick(event.x, event.y, event.receivedMs);
        break;

    case Nextion::FREE_RELEASE:
    case Nextion::RELEASE:
        if (mode == Mode::MANUAL) manual.onRelease();
        break;

    case Nextion::PAGE_CHANGED:
        if (event.argument == Nextion::MODES) {
            const char* reason = modeEntryBlock();
            ESP_LOGI("Nextion", "Mode Selection, owner=%u, entry=%s", unsigned(mode), reason ? reason : "available");
        }
        if (event.argument != Nextion::ARDUINO || nextion.page() != Nextion::ARDUINO) leaveArduinoPanel();
        if (mode == Mode::MANUAL && event.argument != Nextion::FREE) manual.onRelease();
        break; // Navegar conserva el modo y las operaciones.

    default:
        break;
    }
}

bool canRecoverViscometer()
{
    return mode==Mode::MANUAL && nextion.connected() &&
           ((nextion.page()==Nextion::VISC && nextion.manualContext()) ||
            (nextion.page()==Nextion::LIVE && viscometerOwned)) &&
           !modeCancelled && arduinoOutputsIdle() && !errorLatched && !stopRequested &&
           cancellation==Cancellation::None && !espNow.extensionEmergencyLatched();
}

void dispatchBluetooth(const BluetoothMessage& message)
{
    if (!strncmp(message.text,"TEMP=",5)) {
        liveData.onMessage(message);
        return;
    }
    manual.onBluetoothMessage(message);
    liveData.expectSource(manual.measurementSource());
    liveData.onMessage(message);
}

void updateBuzzer()
{
    uint32_t elapsed = 0;
    const auto phase = manual.activeAcquisition(elapsed);
    const auto sound = phase == visc::Air ? SimpleBuzzer::CAL_AIR :
                       phase == visc::Liquid ? SimpleBuzzer::CAL_LIQUID :
                       phase == visc::Measure ? SimpleBuzzer::MEASURE : SimpleBuzzer::SILENT;
    if (autoHardware.waterSound(esp_timer_get_time(),elapsed)) buzzer.update(SimpleBuzzer::WATER,elapsed);
    else buzzer.update(sound, elapsed);
}

void updateActiveMode()
{
    if (modeCancelled || cancellation == Cancellation::Viscometer) {
        manual.update();
        return;
    }
    switch (mode) {
    case Mode::AUTOMATIC:
    case Mode::LABVIEW:
        manual.update();
        break;
    case Mode::MANUAL:
        manual.update();
        if (manual.state() == Manual::State::ERROR && !manual.stopUsesTransaction()) stopSystem(manualError(), true);
        else if (manual.state() == Manual::State::ERROR && !manual.stopping())
            manualText = manual.remoteStopUnconfirmed() ? "Stop not confirmed. Retry STOP." : manualError();
        break;
    default:
        if (stopRequested || emergency.active) manual.update(); // Solo continuar OFF pendiente; ningun modo inactivo actua.
        break;
    }
}

void serviceResults()
{
    if (emergency.active) return; // Emergency owns the checked shutdown and any HMI STOP receipt.
    if (actionPending && manual.result().complete &&
        nextion.complete(actionEvent, manualResult(manual.result().error))) {
        using Action = Manual::Action;
        actionPending = false;
        const auto result = manual.result();
        if (result.error != Manual::Error::NONE) manualText = manualError();
        else if (result.action >= Action::MOTOR1ON && result.action <= Action::MOTOR3OFF) {
            constexpr const char* messages[] = {
                "Motor 1 enabled.", "Motor 1 disabled.", "Motor 2 enabled.",
                "Motor 2 disabled.", "Motor 3 enabled.", "Motor 3 disabled."
            };
            manualText = messages[int(result.action) - int(Action::MOTOR1ON)];
        } else manualText = manual.instrumentStatus();
    }

    if (stopRequested && !manual.stopping() && !actionPending) {
        bool confirmed = !manual.remoteStopUnconfirmed();
        if (!confirmed) {
            if (!errorLatched) systemText = "Remote OFF unconfirmed. Service required.";
            errorLatched = true;
        }
        if (!errorLatched && !manual.reset()) {
            errorLatched = true;
            systemText = "Central stop state unconfirmed. Service required.";
        }
        stopResult = confirmed && !errorLatched ? Nextion::OK : Nextion::LINK_ERROR;
        if (stopResult == Nextion::OK) systemText = "Central stopped. Arduino status unknown.";
        stopRequested = false;
    }
    if (stopReplyPending && !stopRequested && nextion.complete(stopEvent, stopResult)) stopReplyPending = false;
}

void setupVision()
{
    constexpr auto heapCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    const size_t before = heap_caps_get_free_size(heapCaps);
    const uint8_t saved = channel::savedChannel(VISION_CHANNEL);
    const bool ready = espNow.start(channel::Role::central, saved) ||
        (saved != VISION_CHANNEL && espNow.start(channel::Role::central, VISION_CHANNEL));
    if (ready) {
        uint64_t boot;
        uint32_t epoch;
        do { esp_fill_random(&boot, sizeof(boot)); } while (!boot);
        do { epoch = esp_random(); } while (!epoch);
        cameraSession.start(boot, epoch);
    }
    const size_t after = heap_caps_get_free_size(heapCaps);
    ESP_LOGI("Vision", "Internal heap before/after ESP-NOW: %u/%u B", unsigned(before), unsigned(after));
    if (!ready) ESP_LOGE("Vision", "ESP-NOW initialization failed");
}

void updateVision(const uint8_t (&cameraMac)[6])
{
    static bool visionSeen = false;
    auto& lastLoggedSections=visionSections;

    const int64_t now = esp_timer_get_time();
    espNow.service(now);
    if (espNow.takeFailedHeartbeat()) cameraSession.retryHeartbeat(now);
    const bool radioFault = espNow.overflowed();
    if (radioFault || (cameraSession.fencePending() && !cameraSession.synchronized(now)))
        cameraSession.invalidate();
    uint8_t actual = espNow.current();
    const uint16_t allowed = espNow.allowedChannels();
    const bool configuration = configurationOpen();
    if (!configuration && cameraTransaction.active() && !cameraTransaction.automatic() &&
        !cameraSession.fencePending())
        fenceCamera();
    const bool permitted = configuration && !cameraSession.fencePending();
    const bool safeRadioWork = !autoEngaged && mode != Mode::REMOTE && mode != Mode::LABVIEW && !stopRequested && !stationMoving && arduinoOutputsIdle();
    const bool sameChannelAutoConnect = cameraTransaction.active() && cameraTransaction.automatic() &&
        cameraTransaction.operationKind() == channel::Operation::connect;
    const bool automatic = !cameraSession.fencePending() && (safeRadioWork || sameChannelAutoConnect);
    const auto radioAllows = [&](channel::Operation kind) {
        return !radioFault && (safeRadioWork || (kind != channel::Operation::scan &&
                                                 kind != channel::Operation::channelChange));
    };
    cameraTransaction.service((cameraTransaction.automatic() ? automatic : permitted) &&
                              radioAllows(cameraTransaction.operationKind()),
                              cameraSession.synchronized(now), now);
    channel::Packet packet;
    for (unsigned i = 0; i < 8 && espNow.control(packet); ++i) {
        channel::Message message;
        if (!channel::decode(message, packet.data, packet.size, packet.source, channel::Role::camera, allowed))
            continue;
        if (message.type == channel::Type::hello || message.type == channel::Type::status ||
            (message.type == channel::Type::confirm && message.detail == channel::bootstrap)) {
            const auto previous = cameraSession.peerBoot();
            cameraSession.observe(message, packet.received, now, actual,
                                  message.type == channel::Type::hello ? esp_random() : 0);
            if (previous && previous != cameraSession.peerBoot()) cameraTransaction.peerRebooted();
            if (message.type == channel::Type::status && cameraSession.quiescentAfter(now) == packet.received)
                cameraTransaction.observe(message, false, now);
        } else if (cameraSession.accept(message, packet.received, now, actual)) {
            const bool autoWork = (message.detail & channel::automaticTransaction) != 0;
            const auto kind = static_cast<channel::Operation>(message.detail & channel::operationMask);
            const bool allowedWork = (autoWork ? automatic : permitted) && radioAllows(kind);
            if (allowedWork && message.type == channel::Type::confirm && message.target == actual &&
                (message.detail & channel::resultMask) == channel::success &&
                (message.detail & channel::operationMask) == uint16_t(channel::Operation::channelChange) &&
                cameraTransaction.confirming(message) && !channel::saveChannel(actual))
                message.detail = (message.detail & ~channel::resultMask) | channel::failed;
            const auto result = message.detail & channel::resultMask;
            const auto operation = message.detail & channel::operationMask;
            if (!autoWork && allowedWork && message.type == channel::Type::confirm &&
                (result == channel::success || result == channel::failed) &&
                (operation == uint16_t(channel::Operation::connect) || operation == uint16_t(channel::Operation::channelChange)) &&
                cameraTransaction.confirming(message))
                networkConnectionFailed = result == channel::failed;
            cameraTransaction.observe(message, allowedWork, now);
        }
    }
    const uint8_t destination = cameraTransaction.requestedChannel(now);
    if (destination && espNow.transmitIdle()) {
        const bool tuned = espNow.changeCentralChannel(destination);
        cameraTransaction.retuned(tuned, now);
        actual = espNow.current();
        if (tuned) {
            lastVisionRx = -1;
            nextion.setClassification(3, 3, 3);
            ESP_LOGI("Vision", "Station channel %u", unsigned(actual));
        }
    }

    if (mode == Mode::REMOTE) {
        if (nextion.page() == Nextion::REMOTE) remoteEntryAt=0;
        const bool entering = nextion.page()==Nextion::MODES && remoteEntryAt && now-remoteEntryAt<=2000000;
        if (nextion.remoteDepartures()!=remoteEntryDepartures || (!entering && nextion.page()!=Nextion::REMOTE)) {
            nemaX.stop(); nemaY.stop();
            mode=Mode::IDLE; requireModePage=true; systemText="Select a mode";
        }
    }

    channel::Message message;
    uint8_t wire[channel::wireSize];
    if (espNow.transmitIdle() && (cameraSession.outbound(message, now, actual, permitted, true, automatic, cameraTransaction.scanGrace(now)) ||
         (cameraTransaction.outbound(message, now) && cameraSession.stamp(message, now, actual))) &&
        channel::encode(wire, message, channel::Role::central, allowed))
        espNow.send(wire, sizeof(wire), now);

    if (espNow.classification(packet) && packet.size == 3 &&
        packet.data[0] <= 3 && packet.data[1] <= 3 && packet.data[2] <= 3 &&
        !std::memcmp(packet.source, cameraMac, sizeof(cameraMac)) && packet.received >= 0 &&
        now >= packet.received && now - packet.received < VISION_TIMEOUT_US) {
        const auto* sections = packet.data;
        if (lastVisionRx < 0)
            ESP_LOGI("Vision", "Communication %s", visionSeen ? "restored" : "established");
        if (std::memcmp(sections, lastLoggedSections, sizeof(lastLoggedSections)) != 0) {
            ESP_LOGI("Vision", "Sections: %u, %u, %u",
                     unsigned(sections[0]), unsigned(sections[1]), unsigned(sections[2]));
            std::memcpy(lastLoggedSections, sections, sizeof(lastLoggedSections));
        }
        nextion.setClassification(sections[0], sections[1], sections[2]);
        lastVisionRx = packet.received;
        visionSeen = true;
    }

    if (lastVisionRx >= 0 && !visionFresh(now)) {
        nextion.setClassification(3, 3, 3);
        std::memset(lastLoggedSections, 3, sizeof(lastLoggedSections));
        lastVisionRx = -1;
        ESP_LOGW("Vision", "Communication lost");
    }
    if (cameraSession.fencePending() && cameraTransaction.quiescent() && cameraSession.quiescentAfter(now) >= 0)
        cameraSession.clearFence();

    if (configurationOpen()) {
        const char* text = "Ready for configuration";
        if (!cameraSession.synchronized(now)) text = "Waiting for camera";
        else if (cameraSession.fencePending()) text = "Camera configuration recovering";
        else if (cameraTransaction.switching()) text = "Synchronizing network";
        else if (cameraTransaction.active()) text = "Configuration in progress";
        else if (networkConnectionFailed) text = "Network connection failed";
        nextion.configurationStatus(text);
    }
}

void serviceLabView()
{
    if (mode!=Mode::LABVIEW || modeCancelled || !labViewOpen) return;
    const auto now=esp_timer_get_time();
    const bool entering=nextion.page()==Nextion::MODES && labViewEntryAt && now-labViewEntryAt<=2000000;
    if (!nextion.connected() || nextion.labViewDepartures()!=labViewPageGeneration ||
        (!entering && nextion.page()!=Nextion::LABVIEW)) { stopLabView("PAGE EXIT - STOPPED"); return; }
    if (nextion.page()!=Nextion::LABVIEW) return;
    if (labViewEntryAt) { labview::discard(); labViewEntryAt=0; }
    if (errorLatched || !hardwareReady || espNow.extensionEmergencyLatched() || nemaY.travelStatus().fault ||
        stationMoving || cameraTransaction.switching()) { stopLabView("INTERLOCK - STOPPED"); return; }
    const char* reason=labview::update(manual,espNow,liveData,colorData,visionSections,
                                       visionFresh(now),bluetooth.session(),now,autoSequence,automaticInputs(now));
    if (reason) stopLabView(reason);
    else nextion.labViewStatus(labview::status());
}

void serviceAutomatic()
{
    const auto now = esp_timer_get_time();
    if (mode == Mode::AUTOMATIC && !modeCancelled && !stopRequested) {
        if (nextion.page() == Nextion::AUTO) autoEntryAt = 0;
        const bool entering = autoEntryAt && now-autoEntryAt <= 2000000 && nextion.page() == Nextion::MODES;
        if (autoDepartures != nextion.autoDepartures() || (!entering && nextion.page() != Nextion::AUTO)) {
            if (autoEngaged) stopLabView("PAGE EXIT - STOPPED");
            else if (!entering) { mode = Mode::IDLE; requireModePage = true; }
            return;
        }
    }
    if (autoSequence.owner() == Automatic::Owner::None || modeCancelled) return;
    autoEngaged = true;
    if (autoSequence.busy()) viscometerOwned = arduinoOwned = true;
    autoHardware.service(automaticInputs(now),bluetooth.session());
    if (autoSequence.faulted()) stopLabView(autoSequence.status());
}

void reportYTravel()
{
    static bool first = true;
    static SimpleNEMA::TravelStatus previous{};
    constexpr const char* stages[] = {"SEEK", "READY", "FAULT"};
    constexpr const char* blocks[] = {"NONE", "LOWER_LIMIT", "UPPER_LIMIT", "NOT_HOMED",
                                      "SWITCH_SETTLING", "GPIO_FAULT", "TIMER_FAULT"};
    const auto status = nemaY.travelStatus();

    if (first || status.limitHigh != previous.limitHigh)
        ESP_LOGI("Y", "LIMIT=%s", status.limitHigh ? "HIGH" : "LOW");
    if (first || status.request != previous.request) {
        if (status.request)
            ESP_LOGI("Y", "REQUEST=%s DIR=%s", status.request > 0 ? "UP" : "DOWN",
                     status.dirHigh ? "HIGH" : "LOW");
        else
            ESP_LOGI("Y", "REQUEST=STOP");
    }
    if (first || status.blocked != previous.blocked)
        ESP_LOGI("Y", "BLOCKED=%s", blocks[static_cast<unsigned>(status.blocked)]);
    if (first || status.stage != previous.stage)
        ESP_LOGI("Y", "HOMING=%s", stages[static_cast<unsigned>(status.stage)]);
    if (first || status.stage != previous.stage ||
        (!status.moving && (previous.moving || status.steps != previous.steps)))
        ESP_LOGI("Y", "POSITION=%lld REF=%u", static_cast<long long>(status.steps), unsigned(status.referenced));
    if (status.fault && (first || !previous.fault))
        ESP_LOGE("Y", "Fallo del generador STEP. Revisar el diagnóstico y reiniciar");

    previous = status;
    first = false;
}
}

const ColorData& currentColor() { return colorData; }

extern "C" void app_main()
{
    labview::setupConsole();
    ESP_LOGI("Central", "BOOT reset_reason=%d (1 power-on, 3 software, 4 panic, 5/6/7 watchdog, 9 brownout) build %s %s",int(esp_reset_reason()),__DATE__,__TIME__);
    const SimpleNEMA::TravelLimits yLimits{
        static_cast<gpio_num_t>(NEMA_Y_LIMIT_SWITCH), NEMA_Y_POSITIVE_IS_UP,
        NEMA_Y_MAX_STEPS, NEMA_Y_HOMING_SPEED
    };
    bool xReady = nemaX.setup(NEMA_X_STEP, NEMA_X_DIR, false, nullptr, NEMA_ACCELERATION);
    bool yReady = nemaY.setup(NEMA_Y_STEP, NEMA_Y_DIR, false, &yLimits, NEMA_ACCELERATION);
    if (!yReady) ESP_LOGE("NEMA Y", "No se pudo inicializar la proteccion de recorrido");
    nemaX.stop();
    nemaY.stop();

    bool manualReady = manual.setup(nemaX, nemaY, bluetooth);
    hardwareReady = xReady && yReady && manualReady;
    errorLatched = !hardwareReady;

    if (!hardwareReady) systemText = "Hardware initialization failed. Service required.";
    clearObsoleteConfigurationMarker();

    bool bluetoothReady = bluetooth.setupInstrument(SimpleBluetooth::SERVER);
    if (!bluetoothReady) {
        systemText = "Bluetooth initialization failed.";
        ESP_LOGE("Central", "%s", systemText);
    }
    setupVision();
    espNow.startExtension(IOT_EXTENSION_MAC,
        emergencyStop,
        [] { return hardwareReady && !errorLatched && !emergency.active &&
                    cancellation == Cancellation::None && !modeCancelled && !stopRequested && !stopReplyPending; },
        [] { return autoSequence.owner() != Automatic::Owner::None && automaticSite.runPermission && automaticPermitted(); });

    if (!nextion.setup(UART_NUM_2, NEXTION_TX, NEXTION_RX, NEXTION_BAUD)) {
        errorLatched = true;
        systemText = "Nextion initialization failed.";
        ESP_LOGE("Central", "Nextion initialization failed");
    }
    if (!lcd.setup(I2C_NUM_0, LCD_SDA, LCD_SCL)) ESP_LOGW("Central", "LCD unavailable");
    liveData.setup(bluetooth, lcd, nextion, &manual.measurement());

    if (!buzzer.setup(BUZZER_PIN, SimpleBuzzer::PASSIVE, true))
        ESP_LOGE("Central", "Buzzer initialization failed on GPIO%d", int(BUZZER_PIN));

    const bool audioEnabled = bluetoothReady && setupBluetoothAudio();
    constexpr int colorConflict = colorPinConflict(COLORSENSOR_PINS);
    if (colorConflict >= 0)
        ESP_LOGW("Color", "Sensor unavailable: GPIO%d already assigned", colorConflict);
    const bool colorReady = colorConflict < 0 && setupColorSensor(COLORSENSOR_PINS);
    uint32_t previousSession = 0;

    while (true) {
        labview::serviceConsole();
        bluetooth.update();
        nextion.update();
        const bool recoverViscometer = canRecoverViscometer();
        manual.serviceLink(recoverViscometer);

        uint32_t session = bluetooth.session();

        if (previousSession && session != previousSession) {
            if (!recoverViscometer && mode != Mode::IDLE && mode != Mode::REMOTE && cancellation != Cancellation::Viscometer)
                stopSystem("Bluetooth disconnected. Operation aborted.", true);
        }

        if (mode != Mode::IDLE && !nextion.connected())
            stopSystem("Nextion disconnected.", true);

        BluetoothMessage message;
        while (bluetooth.read(message)) dispatchBluetooth(message);

        Nextion::Event event;
        while (nextion.read(event)) dispatchNextion(event);

        updateActiveMode();
        if (yReady) reportYTravel();
        serviceResults();
        updateBuzzer();

        // COLOR SENSOR - shared RGB acquisition for all modes.
        if (colorReady) updateColorSensor();

        liveData.expectSource(manual.measurementSource());
        liveData.update(currentColor());
        publishStatus();
        if (audioEnabled) updateBluetoothAudio(previousSession, session);
        previousSession = session;
        updateVision(VISION_CAMERA_MAC);
        espNow.updateExtension(cameraTransaction.switching());
        serviceCancellation();
        serviceArduinoPanel();
        serviceStationMove();
        serviceLabView();
        serviceAutomatic();
        serviceStartupPage();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
