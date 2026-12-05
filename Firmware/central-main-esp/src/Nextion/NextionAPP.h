#pragma once

#include "system/ColorData.h"
// Nextion de diez paginas y cuatro modos. Implementacion autocontenida ESP-IDF.
// Incluir como "Nextion/NextionAPP.h" desde src/main.cpp.
// No usar simultaneamente con otro propietario de la misma UART.
#include <cstddef>
#include <cstdint>
#include <limits>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
namespace nextion_detail {

enum NextionEventType {
    NX_HELLO = 0x01, NX_HEARTBEAT = 0x02, NX_PAGE_CHANGED = 0x03,
    NX_SELECT_SAMPLE = 0x10, NX_JOYSTICK = 0x11, NX_JOYSTICK_RELEASE = 0x12,
    NX_MODE_REQUEST = 0x13, NX_MANUAL_ACTION = 0x14,
    NX_START_SINGLE = 0x20, NX_START_AUTO = 0x21, NX_STOP = 0x22,
    NX_AUTO_REQUEST = 0x23, NX_VISCOMETER_ACTION = 0x24, NX_CONFIRM = 0x25,
    NX_SET_CONFIG = 0x30, NX_GET_CONFIG = 0x31, NX_RESTORE_DEFAULTS = 0x32,
    NX_GET_STATUS = 0x40, NX_GET_HISTORY = 0x41, NX_GET_TELEMETRY = 0x42,
    NX_FREE_MODE_REQUEST = 0x50, NX_FREE_ACTION = 0x51,
    NX_FREE_JOYSTICK = 0x52, NX_FREE_RELEASE = 0x53,
    NX_CONFIG_ENTER = 0x54, NX_CONFIG_EXIT = 0x55,
    NX_MANUAL_NAV = 0x56, NX_MOTOR_SWITCH = 0x57, NX_CALIBRATE = 0x58, NX_MEASURE_MOTOR = 0x59,
    NX_ARDUINO_ACTION = 0x5A, NX_CONTEXT_STOP = 0x5B, NX_VISC_ARM = 0x5C, NX_SPINDLE = 0x5D, NX_ARDUINO_TOUCH = 0x5E,
    // Eventos locales; no son comandos enviados por UART.
    NX_SYNC_REQUIRED = 0x100, NX_LINK_LOST, NX_JOYSTICK_TIMEOUT
};
enum NextionState {
    NX_IDLE, NX_STARTING, NX_RUNNING_SINGLE, NX_RUNNING_AUTO,
    NX_STOPPING, NX_COMPLETED, NX_ERROR, NX_DISCONNECTED
};
enum NextionResult {
    NX_OK, NX_ACK_TIMEOUT, NX_BUSY, NX_INVALID_ARGUMENT, NX_SENSOR_ERROR,
    NX_MOTOR_FAULT, NX_PLC_FAULT, NX_LINK_ERROR, NX_NVS_ERROR,
    NX_ROTATING_UNAVAILABLE, NX_PROTOCOL_ERROR
};
enum NextionSample { NX_LOW, NX_HIGH };

struct NextionConfig {
    uint16_t rpm;
    uint32_t durationMs;
    uint32_t intervalMs;
    uint32_t lowTenths;       // Decimas de mPa.s
    uint32_t highTenths;
    uint16_t toleranceTenths; // Decimas de porcentaje
};
struct NextionHistory {
    int32_t low[3];  // Decimas de mPa.s; -1 = vacio.
    int32_t high[3];
};
struct NextionStatus {
    NextionSample sample;
    NextionState state;
    int32_t viscosity; // Decimas de mPa.s; -1 = sin medicion.
    NextionResult error;
};
struct NextionEvent {
    NextionEventType type;
    uint8_t sequence;
    uint32_t session;
    uint32_t receivedMs;
    uint32_t evidenceMs;
    NextionSample sample;
    int x, y; // -100..100; NO son RPM ni posiciones fisicas.
    NextionConfig config;
    uint8_t argument; // Final: modo/lado 1..2, accion Arduino 1..3 o viscosimetro 1..4.
};

// Los tipos V2 se conservan por compatibilidad.
struct NextionCentralStatus {
    int mode = 0;
    NextionState state = NX_IDLE;
    bool busy = false;
    int side = 0;
    bool allowMode = false, allowJoy = false, allowManual = false;
    bool allowAuto = false, allowAux = false;
    uint16_t uiMask = 0;
};
struct NextionTelemetry {
    int32_t viscosity = -1, rpm = -1, temperature = -9999;
    bool source = false, valid = false, remoteValid = false, archived = false;
    uint32_t sample = 0; // Solo cambia con mediciones nuevas, nunca con heartbeat/estado.
    char remote[27] = {};
    char speeds[3][16] = {}, measured[8] = {};
    unsigned spindle = 0;
};

struct NextionPacket {
    enum Kind { Frame, Number, Boot, Page } kind;
    uint8_t type, sequence, length;
    uint8_t payload[32];
    uint32_t number;
};

struct NextionParserStats {
    uint32_t frames = 0, version = 0, length = 0, checksum = 0;
    uint32_t partial = 0, noise = 0, nativeErrors = 0;
    uint8_t lastNativeError = 0;
};

class NextionParser {
public:
    void reset();
    void push(uint8_t byte, uint32_t now);
    bool next(NextionPacket &packet);
    void expire(uint32_t now);
    const NextionParserStats &stats() const { return counters; }
private:
    NextionParserStats counters;
    void drop(size_t count);
    uint8_t buffer[128] = {};
    size_t used = 0;
    uint32_t lastByte = 0;
    bool discardString = false;
    int stringEnd = 0;
};

class NextionProtocol {
public:
    enum Phase { Offline, BlockScreen, AskAlive, WaitAlive, AskRevision,
                 WaitRevision, PrimeAlive, WaitPrime, Announce, StartAlive,
                 WaitConnect, AskSession, WaitSession, AskConnection,
                 WaitConnection, Online, AskStatusRevision, WaitStatusRevision,
                 AskDataRevision, WaitDataRevision };
    enum Reason { ExternalFault, UartOverflow, UartBufferFull, UartParity,
                  UartFrame, UartBreak, UartRead, UartWrite, HmiBoot,
                  SequenceConflict, SequenceWindow, RxTimeout, PeerTimeout,
                  AliveTimeout, RevisionTimeout, PrimeTimeout, SessionTimeout,
                  ConnectionTimeout, SessionMismatch, ConnectionRejected,
                  HmiHello, JoystickTimeout, AckTimeout, NegotiationTimeout,
                  StatusRevisionTimeout, DataRevisionTimeout, NavigationQueryTimeout, ReasonCount };
    struct Trace {
        enum Kind { PhaseChanged, NumericReply, Invalidated, Timeout, Tx, Confirmed } kind;
        Phase phase;
        uint32_t at, value;
        char text[32];
    };
    struct Diagnostics {
        NextionParserStats parser;
        Phase phase;
        Reason lastReason;
        uint32_t hello, heartbeat, numbers, invalidPage, invalidations, droppedTrace;
        uint32_t reasons[ReasonCount];
    };
    void receive(uint8_t byte, uint32_t now);
    void tick(uint32_t now);
    void fault(uint32_t now, Reason reason = ExternalFault);
    Diagnostics diagnostics() const;
    bool readTrace(Trace &out);
    void transmitted(const char *command, uint32_t now);
    static const char *phaseName(Phase value);
    static const char *reasonName(Reason value);
    bool connected() const;
    uint32_t autoDepartures() const { return autoDepartures_; }
    void setAutomaticView(const char* text, bool interlock, const char slots[4], int selected);
    uint32_t remoteDepartures() const { return remoteDepartures_; }
    uint32_t labViewDepartures() const { return labViewDepartures_; }
    void labViewStatus(const char* text);
    int page() const { return activePage; }
    void configurationPage(int destination);
    void configurationStatus(const char* text);
    void manualPage(int destination) { manualDestination = destination; manualNavigationAt = 0; }
    bool manualContext() const;
    void setMotorStatus(int8_t a, int8_t b, int8_t c, uint8_t mask, uint8_t softwareMask);
    void enableArduinoTouch(bool enable);
    void setArduinoView(bool present, uint16_t known, uint16_t on, uint16_t requested,
                        const char* connection, const char* feedback);
    bool read(NextionEvent &event, uint32_t now);
    bool ack(const NextionEvent &event, NextionResult result, uint32_t now);
    bool setStatus(const NextionStatus &value, uint32_t now);
    bool setState(NextionState value, uint32_t now);
    bool setSample(NextionSample value, uint32_t now);
    bool setViscosity(int32_t value);
    bool setError(NextionResult value);
    bool setConfig(const NextionConfig &value, uint32_t now);
    bool setHistory(const NextionHistory &value);
    bool addPoint(int32_t viscosity, uint32_t now = 0, bool retained=false);
    bool clearGraph(int lowCp = 250, int highCp = 1650);
    
    // Devuelve un comando ASCII sin terminador. Solo lo llama el escritor UART.
    bool nextCommand(char *out, size_t capacity, uint32_t now);
    static bool validConfig(const NextionConfig &value);
    void useFinalInterface(bool value) { finalInterface = value; }
    bool setCentralStatus(const NextionCentralStatus &value);
    bool setFreeStatus(bool bluetooth, uint8_t state, const char* text,
                       uint8_t mask = 0, bool joystick = false);
    bool setTelemetry(const NextionTelemetry &value);
    void refreshSample(uint32_t sample) { telemetry.sample=sample; newSample=true; }
    void setProductColor(const ColorData& sample);
    void setClassification(uint8_t section1, uint8_t section2, uint8_t section3);
    bool complete(const NextionEvent &event, NextionResult result);

private:
    uint32_t autoDepartures_{};
    char autoText_[64] = "Waiting for Central";
    char autoSlots_[4] = {'-', '-', '-', '-'};
    bool autoInterlock_{};
    int autoSelected_ = -1;
    uint8_t autoDirty_ = 0x3f;
    uint32_t labViewDepartures_{};
    char labViewText[64]{};
    bool labViewTextDirty{};
    int configurationDestination = -1;
    uint32_t configurationNavigationAt = 0;
    char configurationText[64]{};
    bool configurationTextDirty = false;
    int manualDestination = -1, manualSubpage = -1;
    uint32_t manualNavigationAt = 0;
    struct Cached {
        bool used;
        NextionPacket packet;
        uint32_t received;
        int result; // -1 = pendiente de decision del controlador.
        bool ackPending;
        bool retained; // ACK aceptado, esperando DONE.
        int doneResult;
        bool donePending;
    } cache[64] = {};
    Phase phase = Offline;
    bool phaseAwaitingTx = false;
    enum Batch { None, AckBatch, StatusBatch, ConfigBatch, HistoryBatch,
                 ViscosityBatch, CentralBatch, TelemetryBatch, DoneBatch, ClassificationBatch,
                 ManualViewBatch, ProductColorBatch, ArduinoViewBatch } batch = None;
    NextionParser parser;
    NextionStatus status = {NX_LOW, NX_DISCONNECTED, -1, NX_LINK_ERROR};
    NextionConfig config = {};
    NextionHistory history = {{-1,-1,-1},{-1,-1,-1}};
    NextionEvent events[16] = {};
    NextionEvent stopEvent = {}, releaseEvent = {}, joystickEvent = {};
    uint32_t remoteDepartures_ = 0;
    int eventCount = 0, cacheIndex = 0, activePage = -1, blockStep = 0;
    uint32_t generation = 0, lastRx = 0, phaseAt = 0, lastAlive = 0;
    uint32_t attemptAt = 0;
    uint32_t alive = 0, revision = 0, lastJoystick = 0, lastPlot = 0;
    uint32_t scaleAt = 0, lastViscosity = 0;
    uint8_t lastSequence = 0;
    bool sequenceKnown = false, peerSeen = false, sessionConfirmed = false;
    bool syncPending = false, lostPending = false, stopPending = false;
    bool releasePending = false, joystickPending = false, joystickActive = false;
    bool haveStatus = false, haveConfig = false, haveHistory = false;
    bool statusDirty = false, configDirty = false, historyDirty = false, viscosityDirty = false;
    bool statusSent = false, configSent = false, historySent = false;
    bool graphPending = false, clearPending = false;
    int32_t graphValue = -1;
    int graphLowCp = 250, graphHighCp = 1650;
    bool freeTextDirty = false;
    char commands[48][128] = {};
    int commandCount = 0, commandIndex = 0;
    uint8_t sections[3] = {3, 3, 3};
    bool classificationPending = false;
    bool finalInterface = false, centralDirty = false, telemetryDirty = false;
    bool haveCentral = false, haveTelemetry = false, newSample = false;
    int ledSent = -1;
    NextionCentralStatus central;
    NextionTelemetry telemetry;
    Color productColor = Color::UNKNOWN;
    ViscosityType productType = ViscosityType::INVALID;
    bool productColorDirty = true;
    uint32_t lastProductColor = 0;
    bool freeBluetooth = false;
    uint8_t freeState = 0;
    uint8_t freeMask = 0;
    bool freeJoystick = false;
    int8_t motorStates[3] = {-2, -2, -2};
    uint8_t motorMask = 0, softwareMotorMask = 0;
    bool manualViewDirty = false;
    bool arduinoView = false, touchEnabled = false;
    uint16_t touchSerial{}, touchProofs[2]{};
    uint32_t touchSentAt{}, touchIssued[2]{};
    uint8_t pendingTouchOff{};
    NextionEvent touchOff[2]{};
    void discardTouches(unsigned side);
    uint16_t arduinoKnown{}, arduinoOn{}, arduinoRequested{}, arduinoDirty{};
    char arduinoConnection[24]{}, arduinoFeedback[80]{};
    char freeText[80] = "Manual operations not available yet.";
    bool retainedPoint=false;
    uint32_t statusRevision = 0, dataRevision = 0;
    uint32_t lastTelemetry = 0, lastCentral = 0, graphAt = 0;
    NextionEvent doneEvent = {};
    NextionResult completionResult = NX_OK;
    bool pendingDone = false;
    bool nextFinalCommand(char *out, size_t capacity, uint32_t now);
    // The existing HMI records the Home release in rx/ry. Consume it before forwarding Gear.
    enum GearCheck { NoGear, AskGearPage, WaitGearPage, AskGearX, WaitGearX,
                     AskGearY, WaitGearY, ConsumeGear } gearCheck = NoGear;
    NextionEvent gearEvent = {};
    bool resetGear = false;
    uint32_t gearQueryAt = 0, navigationRejectAt = 0;
    bool readGearNumber(uint32_t value, uint32_t now);
    bool nextGearCommand(char *out, uint32_t now);
    void navigationRejected(int type, unsigned sequence, const char* reason, uint32_t now);

    Trace traces[64] = {};
    unsigned traceHead = 0, traceCount = 0;
    uint32_t helloCount = 0, heartbeatCount = 0, numberCount = 0;
    uint32_t invalidPage = 0;
    uint32_t invalidations = 0, droppedTrace = 0;
    Reason lastReason = ExternalFault;
    uint32_t reasonCounts[ReasonCount] = {};
    void trace(Trace::Kind kind, uint32_t now, uint32_t value = 0, const char *text = nullptr);
    void setPhase(Phase value, uint32_t now);

    void start(uint32_t now);
    void handle(const NextionPacket &packet, uint32_t now);
    void handleFrame(const NextionPacket &packet, uint32_t now);
    void neutral(NextionEventType reason, uint32_t now);
    void setPage(int value, uint32_t now);
    void requestSnapshot(uint8_t type);
    void queueEvent(const NextionEvent &event);
    void beginBatch(Batch kind);
    void command(const char *name, int32_t value);
    void finishBatch(uint32_t now);
    int find(const NextionEvent &event) const;
    static bool needsAck(int type);
    static bool validViscosity(int32_t value);
};
} // namespace nextion_detail

// API publica. Todas las llamadas deben hacerse desde la misma tarea.
// Mantener la instancia global/static; contiene buffers y estado del protocolo.
class Nextion {
public:
    enum Page : uint8_t { HOME=0, REMOTE=1, LIVE=2, AUTO=3, MODES=4, FREE=5, CONFIG=6, VISC=7, ARDUINO=8, LABVIEW=9 };
    enum FreeState : uint8_t { FREE_UNAVAILABLE=0, FREE_READY=1, FREE_BUSY=2, FREE_ERROR=3 };
    enum Color : uint8_t { UNKNOWN=0, BLUE=1, GREEN=2 };
    enum Control : uint16_t { AUTOMATIC_MODE=128, AUTO_LEFT=256, AUTO_RIGHT=512 };
    enum EventType : uint8_t {
        NONE=0, PAGE_CHANGED=0x03, JOYSTICK=0x11, RELEASE=0x12,
        MODE_REQUEST=0x13, MANUAL_ACTION=0x14, STOP=0x22,
        AUTO_REQUEST=0x23, VISCOMETER_ACTION=0x24, CONFIRM_PRESSED=0x25,
        STATUS_REQUEST=0x40, TELEMETRY_REQUEST=0x42,
        FREE_MODE_REQUEST=0x50, FREE_ACTION=0x51, FREE_JOYSTICK=0x52, FREE_RELEASE=0x53,
        CONFIG_ENTER=0x54, CONFIG_EXIT=0x55,
        MANUAL_NAV=0x56, MOTOR_SWITCH=0x57, CALIBRATE=0x58, MEASURE_MOTOR=0x59,
        ARDUINO_ACTION=0x5A, CONTEXT_STOP=0x5B, VISC_ARM=0x5C, SPINDLE=0x5D, ARDUINO_TOUCH=0x5E, LINK_LOST=0xF0, LINK_READY=0xF1
    };
    enum Result : uint8_t {
        OK=0, ACK_TIMEOUT=1, BUSY=2, INVALID_ARGUMENT=3, SENSOR_ERROR=4,
        MOTOR_FAULT=5, PLC_FAULT=6, LINK_ERROR=7, NVS_ERROR=8,
        NOT_CONFIGURED=9, PROTOCOL_ERROR=10
    };
    struct Event {
        EventType type=NONE;
        uint8_t sequence=0, argument=0;
        int8_t x=0, y=0;
        uint32_t session=0, receivedMs=0, evidenceMs=0;
    };
    struct Status {
        uint8_t mode=0, runState=7, side=0;
        // runState: 0 idle,1 starting,2/3 running,4 stopping,5 completed,6 error,7 unknown.
        bool busy=false, allowMode=false, allowJoy=false, allowMan=false;
        bool allowAuto=false, allowAux=false;
        uint16_t uiMask=0;
    };
    struct Telemetry {
        // Unidades fisicas. NaN significa que ese campo no tiene dato.
        float viscosity=std::numeric_limits<float>::quiet_NaN(), rpm=std::numeric_limits<float>::quiet_NaN(), temperature=std::numeric_limits<float>::quiet_NaN();
        bool source=false, valid=false, remoteValid=false, archived=false;
        double motorRpm[3]={std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::quiet_NaN()};
        unsigned spindle=0;
        const char* measured="INVALID";
        const char* remote="NO DATA";
        // Identificador de adquisicion: repetirlo NO rejuvenece los datos.
        // 0 significa actualizar validez/texto sin anunciar una muestra nueva.
        uint32_t sample=0;
    };
    Nextion() = default;
    Nextion(const Nextion&) = delete;
    Nextion& operator=(const Nextion&) = delete;
    bool setup(uart_port_t port=UART_NUM_2, gpio_num_t tx=GPIO_NUM_17,
               gpio_num_t rx=GPIO_NUM_16, int baud=9600);
    // Llamar aproximadamente cada 10 ms. No abre tareas ni controla motores.
    void update();
    bool connected() const;
    int page() const { return protocol_.page(); }
    bool read(Event& event);
    void configurationPage(Page destination) { protocol_.configurationPage(destination); }
    void configurationStatus(const char* text) { protocol_.configurationStatus(text); }
    void manualPage(Page destination) { protocol_.manualPage(destination); }
    bool manualContext() const { return protocol_.manualContext(); }
    void setMotorStatus(int8_t a, int8_t b, int8_t c, uint8_t mask, uint8_t softwareMask) { protocol_.setMotorStatus(a, b, c, mask, softwareMask); }
    void setArduinoView(bool present, uint16_t known, uint16_t on, uint16_t requested,
                        const char* connection, const char* feedback)
    { protocol_.setArduinoView(present, known, on, requested, connection, feedback); }
    void enableArduinoTouch(bool enable) { protocol_.enableArduinoTouch(enable); }
    bool setStatus(const Status& status);
    // Permisos libres: revocados fuera de mode=3 READY y al perder la negociacion.
    bool setFreeStatus(bool bluetooth, FreeState state, const char* text,
                       uint8_t mask = 0, bool joystick = false);
    bool setTelemetry(const Telemetry& telemetry);
    void setClassification(uint8_t section1, uint8_t section2, uint8_t section3);
    // Estos setters cambian campos; llamar commitTelemetry(id) SOLO al recibir datos nuevos.
    bool setViscosity(float value);
    bool setRPM(float value);
    bool setTemperature(float value);
    void setProductColor(const ColorData& sample) { protocol_.setProductColor(sample); }
    bool setSource(bool connected, bool valid);
    uint32_t autoDepartures() const { return protocol_.autoDepartures(); }
    void setAutomaticView(const char* text, bool interlock, const char slots[4], int selected);
    uint32_t remoteDepartures() const { return protocol_.remoteDepartures(); }
    uint32_t labViewDepartures() const { return protocol_.labViewDepartures(); }
    void labViewStatus(const char* text) { protocol_.labViewStatus(text); }
    bool setRemoteStatus(const char* text, bool valid=true);
    bool commitTelemetry(uint32_t sample);
    bool addViscositySample(float value, uint32_t receivedAt, bool retained=false);
    bool clearGraph(int lowCp = 250, int highCp = 1650);
    // Conservar el Event original. Comprobar retorno; no hay ACK automatico de exito.
    bool ack(const Event& event, uint8_t result=OK);
    bool complete(const Event& event, uint8_t result=OK);
    const char* phase() const;
    const char* lastError() const;
private:
    nextion_detail::NextionProtocol protocol_;
    nextion_detail::NextionCentralStatus status_;
    nextion_detail::NextionTelemetry telemetry_;
    uart_port_t port_=UART_NUM_2;
    QueueHandle_t uartEvents_=nullptr;
    bool initialized_=false, announced_=false, readyPending_=false;
    bool lostPending_=false, releasePending_=false, txPending_=false;
    uint8_t freeMask_=0;
    bool freeJoystick_=false;
    unsigned invalidations_=0;
    uint32_t session_=0, lastUpdate_=0;
    char transmitted_[128]={};
    static uint32_t now();
    static bool scaled(float value, bool signedValue, int32_t& result);
    static void sanitize(char* out, size_t capacity, const char* text);
    static Event convert(const nextion_detail::NextionEvent& event);
    static nextion_detail::NextionEvent convert(const Event& event);
    void safeView();
    void inspectFault();
    void syncView();
    bool allowed(const Event& event) const;
    bool publishTelemetry();
};
