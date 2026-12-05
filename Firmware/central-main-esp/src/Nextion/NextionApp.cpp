#include "NextionAPP.h"
#include "config/settings.h"
#include "esp_random.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <climits>
#include "esp_timer.h"
#include "esp_log.h"
namespace nextion_detail {

static bool stopRequest(int type) { return type == NX_STOP || type == NX_CONTEXT_STOP; }

static int payloadLength(int type)
{
    switch (type) {
    case NX_ARDUINO_TOUCH: return 3;
    case NX_HELLO: case NX_HEARTBEAT: case NX_SELECT_SAMPLE:
    case NX_PAGE_CHANGED: case NX_MODE_REQUEST: case NX_MANUAL_ACTION: case NX_AUTO_REQUEST:
    case NX_VISCOMETER_ACTION: case NX_FREE_MODE_REQUEST: case NX_FREE_ACTION:
    case NX_VISC_ARM: case NX_SPINDLE: case NX_CALIBRATE:
    case NX_MANUAL_NAV: case NX_MEASURE_MOTOR: case NX_ARDUINO_ACTION: case NX_CONTEXT_STOP: return 1;
    case NX_JOYSTICK: case NX_CONFIRM: case NX_FREE_JOYSTICK: case NX_MOTOR_SWITCH: return 2;
    case NX_SET_CONFIG: return 20;
    case NX_JOYSTICK_RELEASE: case NX_START_SINGLE: case NX_START_AUTO:
    case NX_STOP: case NX_GET_CONFIG: case NX_RESTORE_DEFAULTS:
    case NX_GET_STATUS: case NX_GET_HISTORY: case NX_GET_TELEMETRY: case NX_FREE_RELEASE:
    case NX_CONFIG_ENTER: case NX_CONFIG_EXIT: return 0;
    default: return -1;
    }
}
static uint32_t le32(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
           (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
static uint16_t le16(const uint8_t *p) { return p[0] | (uint16_t(p[1]) << 8); }
static uint32_t increment(uint32_t n) { return n >= 2147483647U ? 1 : n + 1; }
static bool sameConfig(const NextionConfig &a, const NextionConfig &b)
{
    return a.rpm == b.rpm && a.durationMs == b.durationMs && a.intervalMs == b.intervalMs &&
           a.lowTenths == b.lowTenths && a.highTenths == b.highTenths &&
           a.toleranceTenths == b.toleranceTenths;
}

void NextionParser::reset() { used = 0; discardString = false; stringEnd = 0; }
void NextionParser::expire(uint32_t now)
{
    if ((used || discardString) && now - lastByte >= 100) { ++counters.partial; reset(); }
}
void NextionParser::drop(size_t count)
{
    memmove(buffer, buffer + count, used - count);
    used -= count;
}
void NextionParser::push(uint8_t byte, uint32_t now)
{
    expire(now);
    lastByte = now;
    if (discardString) {
        stringEnd = byte == 0xff ? stringEnd + 1 : 0;
        if (stringEnd == 3) reset();
        return;
    }
    if (used == sizeof(buffer)) {
        if (buffer[0] == 0x70) {
            discardString = true;
            stringEnd = byte == 0xff ? 1 : 0;
            used = 0;
            return;
        }
        drop(1);
    }
    buffer[used++] = byte;
}
bool NextionParser::next(NextionPacket &packet)
{
    while (used) {
        if (buffer[0] == 0xa5) {
            if (used < 2) return false;
            if (buffer[1] != 0x5a) { drop(1); continue; }
            if (used < 6) return false;
            const int length = payloadLength(buffer[3]);
            if (buffer[2] != 1) { ++counters.version; drop(1); continue; }
            if (length < 0 || buffer[5] != length) { ++counters.length; drop(1); continue; }
            const size_t total = length + 7;
            if (used < total) return false;
            uint8_t checksum = 0;
            for (size_t i = 2; i < total - 1; ++i) checksum ^= buffer[i];
            if (checksum != buffer[total - 1]) { ++counters.checksum; drop(1); continue; }
            packet = {};
            packet.kind = NextionPacket::Frame;
            packet.type = buffer[3]; packet.sequence = buffer[4]; packet.length = length;
            memcpy(packet.payload, buffer + 6, length);
            ++counters.frames;
            drop(total);
            return true;
        }
        size_t length = 4;
        switch (buffer[0]) {
        case 0x71: length = 8; break;
        case 0x66: length = 5; break;
        case 0x65: length = 7; break;
        case 0x67: case 0x68: length = 9; break;
        case 0x70:
            length = 0;
            for (size_t i = 3; i < used; ++i) {
                if (buffer[i] == 0xff && buffer[i-1] == 0xff && buffer[i-2] == 0xff) {
                    length = i + 1; break;
                }
            }
            if (!length) return false;
            break;
        case 0x00:
            if (used < 2) return false;
            if (buffer[1] == 0) length = 6; // 00 00 00 FF FF FF de arranque.
            break;
        case 0x01: case 0x02: case 0x03: case 0x04: case 0x05: case 0x06:
        case 0x09: case 0x11: case 0x12: case 0x1a: case 0x1b: case 0x1c:
        case 0x1d: case 0x1e: case 0x1f: case 0x20: case 0x23: case 0x24:
        case 0x86: case 0x87: case 0x88: case 0x89: case 0xfd: case 0xfe: break;
        default: ++counters.noise; drop(1); continue;
        }
        if (used < length) return false;
        if (buffer[length-1] != 0xff || buffer[length-2] != 0xff || buffer[length-3] != 0xff) {
            drop(1); continue;
        }
        packet = {};
        bool emit = true;
        if (buffer[0] == 0x71) { packet.kind = NextionPacket::Number; packet.number = le32(buffer+1); }
        else if (buffer[0] == 0x88) packet.kind = NextionPacket::Boot;
        else if (buffer[0] == 0x66) { packet.kind = NextionPacket::Page; packet.number = buffer[1]; }
        else {
            emit = false;
            if (buffer[0] <= 0x24 && buffer[0] != 0x01 && !(buffer[0] == 0 && length == 6)) {
                ++counters.nativeErrors;
                counters.lastNativeError = buffer[0];
            }
        }
        drop(length);
        if (emit) return true;
    }
    return false;
}

const char *NextionProtocol::phaseName(Phase value)
{
    static const char *names[] = {"Offline", "BlockScreen", "AskAlive", "WaitAlive",
        "AskRevision", "WaitRevision", "PrimeAlive", "WaitPrime", "Announce",
        "StartAlive", "WaitConnect", "AskSession", "WaitSession", "AskConnection",
        "WaitConnection", "Online", "AskStatusRevision", "WaitStatusRevision", "AskDataRevision", "WaitDataRevision"};
    return names[value];
}
const char *NextionProtocol::reasonName(Reason value)
{
    static const char *names[] = {"external", "uart_fifo_overflow", "uart_buffer_full",
        "uart_parity", "uart_frame", "uart_break", "uart_read_failed", "uart_write_failed",
        "hmi_boot", "sequence_conflict", "sequence_out_of_window", "rx_valid_frame_2000ms",
        "heartbeat_confirmation_2000ms", "get_alive_1000ms", "get_cfgRev_1000ms",
        "prime_window_500ms", "get_session_1000ms", "get_conn_1000ms",
        "session_mismatch", "conn_not_one", "hello_after_online", "joystick_250ms", "ack_1500ms",
        "negotiation_total_6000ms", "get_statusRev_1000ms", "get_dataRev_1000ms", "navigation_query_500ms"};
    return names[value];
}
void NextionProtocol::trace(Trace::Kind kind, uint32_t now, uint32_t value, const char *text)
{
    if (traceCount == 64) { ++droppedTrace; return; }
    Trace &item = traces[(traceHead + traceCount++) % 64];
    item = {}; item.kind = kind; item.phase = phase; item.at = now; item.value = value;
    if (text) snprintf(item.text, sizeof(item.text), "%s", text);
}
void NextionProtocol::setPhase(Phase value, uint32_t now)
{
    if (phase == value) return;
    Phase old = phase;
    phase = value; phaseAt = now; phaseAwaitingTx = false;
    trace(Trace::PhaseChanged, now, old);
}
bool NextionProtocol::readTrace(Trace &out)
{
    if (!traceCount) return false;
    out = traces[traceHead]; traceHead = (traceHead + 1) % 64; --traceCount;
    return true;
}
NextionProtocol::Diagnostics NextionProtocol::diagnostics() const
{
    Diagnostics result = {parser.stats(), phase, lastReason, helloCount, heartbeatCount,
                          numberCount, invalidPage, invalidations, droppedTrace, {}};
    memcpy(result.reasons, reasonCounts, sizeof(reasonCounts));
    return result;
}
void NextionProtocol::transmitted(const char *command, uint32_t now)
{
    // Medir las esperas desde que el adaptador entrega el comando al driver,
    // no desde que lo eligio: puede haber una pausa de tarea entre ambas cosas.
    if (touchEnabled && touchProofs[0] && strncmp(command, "pArduino.nHoldProof.val=", 24) == 0) {
        // A touch cannot echo the new proof before its bytes arrive at the HMI.
        // Cap at wire time so a delayed service tick cannot make an old proof fresh.
        const uint32_t wireMs = uint32_t(strlen(command)) * 10000 / NEXTION_BAUD;
        const uint32_t elapsed = now - touchSentAt;
        touchIssued[0] = touchSentAt + (elapsed < wireMs ? elapsed : wireMs);
    }
    if (phaseAwaitingTx) { phaseAt = now; phaseAwaitingTx = false; }
    if (strncmp(command, "alive=", 6) == 0) lastAlive = now;
    if (strncmp(command, "vaLedState=", 11) == 0) ledSent = command[11] - '0';
    // La aceptacion se comprueba con get session/get conn y HEARTBEAT; TX no la prueba.
    if (phase != Online) trace(Trace::Tx, now, 0, command);
}

static bool motorRequest(int type)
{
    return type == NX_MOTOR_SWITCH || type == NX_CALIBRATE || type == NX_MEASURE_MOTOR ||
           type == NX_VISC_ARM || type == NX_SPINDLE;
}

bool NextionProtocol::needsAck(int type)
{
    return type == NX_SELECT_SAMPLE || type == NX_START_SINGLE || type == NX_START_AUTO ||
           stopRequest(type) || type == NX_SET_CONFIG || type == NX_RESTORE_DEFAULTS ||
           type == NX_MODE_REQUEST || type == NX_MANUAL_ACTION || type == NX_AUTO_REQUEST ||
           type == NX_VISCOMETER_ACTION || type == NX_CONFIRM ||
           type == NX_FREE_MODE_REQUEST || type == NX_FREE_ACTION || type == NX_ARDUINO_ACTION || type == NX_ARDUINO_TOUCH ||
           type == NX_CONFIG_ENTER || type == NX_CONFIG_EXIT || type == NX_MANUAL_NAV || motorRequest(type);
}
bool NextionProtocol::validViscosity(int32_t value) { return value >= -1 && value <= 9999999; }
bool NextionProtocol::validConfig(const NextionConfig &c)
{
    // Rango y representacion de la UI. Los limites mecanicos se validan fuera.
    return c.rpm >= 10 && c.rpm <= 1000 && c.rpm % 10 == 0 &&
           c.durationMs >= 5000 && c.durationMs <= 600000 && c.durationMs % 5000 == 0 &&
           c.intervalMs >= 100 && c.intervalMs <= 10000 && c.intervalMs % 100 == 0 &&
           c.intervalMs <= c.durationMs &&
           c.lowTenths >= 100 && c.lowTenths <= 100000 && c.lowTenths % 100 == 0 &&
           c.highTenths >= 500 && c.highTenths <= 500000 && c.highTenths % 500 == 0 &&
           c.toleranceTenths >= 10 && c.toleranceTenths <= 500 && c.toleranceTenths % 10 == 0;
}
bool NextionProtocol::connected() const
{
    return phase == Online && sessionConfirmed && peerSeen && statusSent &&
           (finalInterface || (configSent && historySent));
}
bool NextionProtocol::manualContext() const
{
    return connected() && manualDestination < 0 &&
           (activePage == Nextion::FREE ||
            ((activePage == Nextion::VISC || activePage == Nextion::ARDUINO) && activePage == manualSubpage));
}

void NextionProtocol::setMotorStatus(int8_t a, int8_t b, int8_t c, uint8_t mask, uint8_t softwareMask)
{
    if (motorStates[0] == a && motorStates[1] == b && motorStates[2] == c && motorMask == mask &&
        softwareMotorMask == softwareMask) return;
    motorStates[0] = a;
    motorStates[1] = b;
    motorStates[2] = c;
    motorMask = mask;
    softwareMotorMask = softwareMask;
    manualViewDirty = true;
}
void NextionProtocol::navigationRejected(int type, unsigned sequence, const char* reason, uint32_t now)
{
    if ((type != NX_CONFIG_ENTER && type != NX_CONFIG_EXIT) ||
        (navigationRejectAt && now - navigationRejectAt < 1000)) return;
    navigationRejectAt = now;
    ESP_LOGW("Nextion", "%s rejected, seq=%u reason=%s",
             type == NX_CONFIG_ENTER ? "CONFIG_ENTER" : "CONFIG_EXIT", sequence, reason);
}
bool NextionProtocol::readGearNumber(uint32_t value, uint32_t now)
{
    GearCheck next;
    switch (gearCheck) {
    case WaitGearPage: next = value == Nextion::HOME ? AskGearX : NoGear; break;
    case WaitGearX: next = value >= 418 && value <= 469 ? AskGearY : NoGear; break;
    case WaitGearY: next = value >= 265 && value <= 310 ? ConsumeGear : NoGear; break;
    default: return false;
    }
    const int slot = find(gearEvent);
    if (connected() && activePage == Nextion::HOME && !resetGear && slot >= 0 &&
        cache[slot].result < 0 && next != NoGear) {
        gearCheck = next;
    } else {
        navigationRejected(NX_CONFIG_ENTER, gearEvent.sequence, "NO_FRESH_HOME_TOUCH", now);
        if (slot >= 0 && cache[slot].result < 0) {
            cache[slot].result = NX_INVALID_ARGUMENT;
            cache[slot].ackPending = true;
        }
        gearCheck = NoGear;
    }
    return true;
}
bool NextionProtocol::nextGearCommand(char* out, uint32_t now)
{
    if (gearCheck == WaitGearPage || gearCheck == WaitGearX || gearCheck == WaitGearY) return false;
    if (resetGear || gearCheck == ConsumeGear) {
        const int slot = find(gearEvent);
        if (!resetGear && connected() && activePage == Nextion::HOME &&
            slot >= 0 && cache[slot].result < 0 && eventCount < 16)
            queueEvent(gearEvent);
        else if (gearCheck != NoGear && slot >= 0 && cache[slot].result < 0) {
            cache[slot].result = NX_BUSY;
            cache[slot].ackPending = true;
        }
        resetGear = false;
        gearCheck = NoGear;
        strcpy(out, "rx=0");
        return true;
    }
    switch (gearCheck) {
    case AskGearPage: gearCheck = WaitGearPage; strcpy(out, "get dp"); break;
    case AskGearX: gearCheck = WaitGearX; strcpy(out, "get rx"); break;
    case AskGearY: gearCheck = WaitGearY; strcpy(out, "get ry"); break;
    default: return false;
    }
    gearQueryAt = now;
    return true;
}
void NextionProtocol::neutral(NextionEventType reason, uint32_t now)
{
    joystickPending = joystickActive = false;
    int retained = 0;
    for (int i = 0; i < eventCount; ++i)
        if (events[i].type != NX_FREE_JOYSTICK) events[retained++] = events[i];
    eventCount = retained;
    releaseEvent = {};
    releaseEvent.type = reason;
    releaseEvent.session = generation;
    releaseEvent.receivedMs = now;
    releasePending = true;
}
void NextionProtocol::fault(uint32_t now, Reason reason)
{
    enableArduinoTouch(false);
    pendingTouchOff = 0;
    lastReason = reason; ++invalidations;
    ++reasonCounts[reason];
    trace(Trace::Invalidated, now, reason);
    if (phase != Offline) lostPending = true;
    setPhase(Offline, now);
    generation = increment(generation);
    parser.reset();
    eventCount = 0;
    memset(cache, 0, sizeof(cache));
    cacheIndex = 0; sequenceKnown = false;
    stopPending = syncPending = false;
    peerSeen = sessionConfirmed = false;
    statusSent = configSent = historySent = false;
    haveStatus = false; // El controlador debe publicar el estado real de nuevo.
    haveCentral = false; centralDirty = false; pendingDone = false;
    newSample = false;
    telemetryDirty = haveTelemetry;
    status.state = NX_DISCONNECTED; status.viscosity = -1; status.error = NX_LINK_ERROR;
    statusDirty = configDirty = historyDirty = viscosityDirty = false;
    graphPending = clearPending = false;
    if (activePage == Nextion::AUTO) ++autoDepartures_;
    if (activePage == Nextion::REMOTE) ++remoteDepartures_;
    if (activePage == Nextion::LABVIEW) ++labViewDepartures_;
    activePage = -1;
    manualDestination = manualSubpage = -1;
    configurationDestination = -1;
    resetGear = false;
    gearCheck = NoGear;
    batch = None; commandCount = commandIndex = 0;
    neutral(NX_JOYSTICK_RELEASE, now);
}
void NextionProtocol::start(uint32_t now)
{
    ledSent = -1;
    generation = increment(generation);
    setPhase(BlockScreen, now); blockStep = 0; lastRx = attemptAt = now;
    peerSeen = sessionConfirmed = false;
    statusSent = configSent = historySent = false;
    statusDirty = haveStatus; configDirty = haveConfig; historyDirty = haveHistory;
    centralDirty = haveCentral; telemetryDirty = haveTelemetry; pendingDone = false;
    classificationPending = true;
    eventCount = 0; cacheIndex = 0; sequenceKnown = false;
    memset(cache, 0, sizeof(cache));
    stopPending = false;
    neutral(NX_JOYSTICK_RELEASE, now);
    batch = None; commandCount = commandIndex = 0;
}
void NextionProtocol::setPage(int value, uint32_t now)
{
    if (value < 0 || value > (finalInterface ? Nextion::LABVIEW : 3) || value == activePage) return;
    if (activePage == Nextion::ARDUINO) enableArduinoTouch(false);
    if ((!finalInterface && activePage == 1) || activePage == Nextion::FREE) neutral(NX_JOYSTICK_RELEASE, now);
    if (activePage == Nextion::AUTO) ++autoDepartures_;
    if (activePage == Nextion::REMOTE) ++remoteDepartures_;
    if (activePage == Nextion::LABVIEW) ++labViewDepartures_;
    activePage = value;
    freeTextDirty = true;
    if (value == manualDestination) manualDestination = -1;
    if (value != Nextion::VISC && value != Nextion::ARDUINO) manualSubpage = -1;
    manualViewDirty = true;
    arduinoView = false;
    if (batch == ManualViewBatch || batch == ProductColorBatch || batch == ArduinoViewBatch) finishBatch(now);
    if (value == Nextion::LIVE || value == Nextion::VISC) telemetryDirty = haveTelemetry;
    if (value == Nextion::LIVE) {
        productColorDirty = true;
        lastProductColor = now - 250;
    }
    if (value == configurationDestination) configurationDestination = -1;
    if (finalInterface && (value == Nextion::HOME || gearCheck != NoGear)) resetGear = true;
    if (value == Nextion::AUTO) autoDirty_ = 0x3f;
    if (value == Nextion::LABVIEW) labViewTextDirty = true;
    if (value == Nextion::CONFIG) configurationTextDirty = configurationText[0];
    graphPending = false;
    if (!finalInterface) clearPending = value == 2;
    scaleAt = now;
    if (finalInterface && batch == TelemetryBatch) { batch = None; commandCount = commandIndex = 0; telemetryDirty = haveTelemetry; }
}
void NextionProtocol::receive(uint8_t byte, uint32_t now)
{
    parser.push(byte, now);
    NextionPacket packet;
    while (parser.next(packet)) handle(packet, now);
}
void NextionProtocol::handle(const NextionPacket &p, uint32_t now)
{
    if (p.kind == NextionPacket::Boot) { fault(now, HmiBoot); return; }
    if (p.kind == NextionPacket::Page) {
        setPage(p.number, now);

        return;
    }
    if (p.kind == NextionPacket::Number) {
        ++numberCount;
        if (phase == Online && readGearNumber(p.number, now)) return;
        trace(Trace::NumericReply, now, p.number);
        if (phase == WaitAlive) {
            alive = p.number & 0x7fffffff;
            setPhase(AskRevision, now);
        } else if (phase == WaitRevision) {
            revision = increment(p.number & 0x7fffffff);
            setPhase(finalInterface ? AskStatusRevision : PrimeAlive, now);
            if (!finalInterface) syncPending = true;
        } else if (phase == WaitStatusRevision) {
            statusRevision = p.number & 0x7fffffff;
            setPhase(AskDataRevision, now);
        } else if (phase == WaitDataRevision) {
            dataRevision = p.number & 0x7fffffff;
            setPhase(PrimeAlive, now); syncPending = true;
        } else if (phase == WaitSession) {
            if (p.number != generation) { fault(now, SessionMismatch); return; }
            setPhase(AskConnection, now);
        } else if (phase == WaitConnection) {
            if (p.number != 1) { fault(now, ConnectionRejected); return; }
            sessionConfirmed = true;
            setPhase(Online, now);
            trace(Trace::Confirmed, now, generation, "session+conn; waiting HEARTBEAT");
        }
        return;
    }
    if ((p.type == NX_HELLO || p.type == NX_HEARTBEAT || p.type == NX_PAGE_CHANGED) &&
        p.payload[0] > (finalInterface ? Nextion::LABVIEW : 3)) { ++invalidPage; return; }
    if (finalInterface && (p.type == NX_SELECT_SAMPLE || p.type == NX_START_SINGLE || p.type == NX_START_AUTO ||
        p.type == NX_SET_CONFIG || p.type == NX_GET_CONFIG || p.type == NX_RESTORE_DEFAULTS || p.type == NX_GET_HISTORY)) return;
    if (p.type == NX_HELLO) ++helloCount;
    if (p.type == NX_HEARTBEAT) ++heartbeatCount;
    if (phase == Offline) {
        if (finalInterface && p.type != NX_HELLO && p.type != NX_HEARTBEAT) return;
        start(now);
    }
    // HELLO tras haber confirmado el enlace significa que la HMI perdio su sesion.
    if (p.type == NX_HELLO && phase == Online && peerSeen) { fault(now, HmiHello); start(now); }
    if (finalInterface && phase == Online && sequenceKnown &&
        (p.type == NX_PAGE_CHANGED || p.type == NX_HEARTBEAT)) {
        const uint8_t advance = uint8_t(p.sequence - lastSequence);
        if (!advance || advance >= 128) return;
    }
    lastRx = now;
    if (p.type == NX_HELLO || p.type == NX_HEARTBEAT || p.type == NX_PAGE_CHANGED) setPage(p.payload[0], now);
    if (phase != Online) return; // Nunca guardar actuaciones del handshake.
    handleFrame(p, now);
}
void NextionProtocol::requestSnapshot(uint8_t type)
{
    if (finalInterface) {
        if (type == NX_GET_STATUS || type == NX_PAGE_CHANGED) centralDirty = haveCentral;
        if (type == NX_GET_TELEMETRY) telemetryDirty = haveTelemetry;
        return;
    }
    if (type == NX_GET_STATUS) statusDirty = haveStatus;
    if (type == NX_GET_CONFIG) configDirty = haveConfig;
    if (type == NX_GET_HISTORY) historyDirty = haveHistory;
}
void NextionProtocol::queueEvent(const NextionEvent &event)
{
    if (eventCount < 16) events[eventCount++] = event;
}
void NextionProtocol::handleFrame(const NextionPacket &p, uint32_t now)
{
    const bool touch = p.type == NX_ARDUINO_TOUCH;
    const bool release = touch && (p.payload[0] == 5 || p.payload[0] == 6);
    const bool hold = touch && (p.payload[0] == 3 || p.payload[0] == 4);
    const uint16_t proof = touch ? le16(p.payload + 1) : 0;
    const unsigned proofSlot = proof == touchProofs[0] ? 0 : 1;
    // An expired press must not advance the sequence or occupy a cache slot
    // belonging to a newer physical touch after UART sequence rollover.
    if (touch && !release && (!finalInterface || !touchEnabled || !manualContext() ||
        activePage != Nextion::ARDUINO || stopPending || p.payload[0] < 1 || p.payload[0] > 4 ||
        !proof || proof != touchProofs[proofSlot] || now - touchIssued[proofSlot] >= ARDUINO_TOUCH_MAX_AGE_MS)) return;
    // Cache acotada: duplicados no repiten operaciones ni renuevan joystick.
    for (int i = 0; i < 64; ++i) {
        Cached &c = cache[i];
        if (!c.used || now - c.received >= 3000 || c.packet.sequence != p.sequence) continue;
        if (c.packet.type != p.type || c.packet.length != p.length ||
            memcmp(c.packet.payload, p.payload, p.length) != 0) {
            fault(now, SequenceConflict); // No ejecutar ni confirmar la secuencia ambigua.
            return;
        }
        if (needsAck(p.type) && !hold && c.result >= 0) c.ackPending = true;
        if (finalInterface && c.doneResult >= 0) c.donePending = true;
        navigationRejected(p.type, p.sequence, "DUPLICATE", now);
        requestSnapshot(p.type);
        return;
    }
    if (sequenceKnown) {
        const uint8_t delta = uint8_t(p.sequence - lastSequence);
        if ((delta == 0 || delta >= 128) && p.type != NX_STOP &&
            p.type != NX_JOYSTICK_RELEASE && p.type != NX_FREE_RELEASE && !release) {
            if (p.type == NX_CONTEXT_STOP || touch) return;
            if (p.type == NX_CONFIG_ENTER || p.type == NX_CONFIG_EXIT) {
                navigationRejected(p.type, p.sequence, "STALE_SEQUENCE", now);
                return;
            }
            fault(now, SequenceWindow);
            return;
        }
        if (delta > 0 && delta < 128) lastSequence = p.sequence;
    } else { lastSequence = p.sequence; sequenceKnown = true; }
    int slot = -1;
    for (int offset = 0; offset < 64; ++offset) {
        int candidate = (cacheIndex + offset) % 64;
        if (!cache[candidate].retained) { slot = candidate; break; }
    }
    if (slot < 0) { fault(now, SequenceWindow); return; }
    Cached &c = cache[slot];
    cacheIndex = (slot + 1) % 64;
    c = {}; c.used = true; c.packet = p; c.received = now; c.result = c.doneResult = -1;
    if (p.type == NX_HEARTBEAT && !peerSeen) {
        peerSeen = true;
        if (finalInterface) {
            centralDirty = haveCentral;
            if (batch == CentralBatch) { batch = None; commandCount = commandIndex = 0; }
        }
        trace(Trace::Confirmed, now, generation, "HEARTBEAT received");
    }
    if (p.type == NX_HELLO || p.type == NX_HEARTBEAT) return;

    NextionEvent event = {};
    event.type = NextionEventType(p.type); event.sequence = p.sequence;
    event.session = generation; event.receivedMs = now;
    if (p.length == 1) event.argument = p.payload[0];
    if (touch) {
        event.argument = p.payload[0];
        if (release) {
            const unsigned side = (event.argument - 1) % 2;
            discardTouches(side);
            touchOff[side] = event;
            pendingTouchOff |= 1u << side;
            return;
        }
        event.evidenceMs = touchIssued[proofSlot];
        if (hold) {
            c.result = NX_OK; // A renewal has no HMI transaction or receipt ACK.
            queueEvent(event);
            return;
        }
    }
    if (p.type == NX_MOTOR_SWITCH) {
        event.argument = p.payload[0];
        event.x = p.payload[1];
    }
    if (p.type == NX_SELECT_SAMPLE && p.payload[0] <= 1) event.sample = NextionSample(p.payload[0]);
    if (p.type == NX_FREE_JOYSTICK) {
        if (stopPending || releasePending || manualDestination >= 0) return;
        event.x = int8_t(p.payload[0]);
        event.y = int8_t(p.payload[1]);
        if (event.x < -100 || event.x > 100 || event.y < -100 || event.y > 100) return;
        queueEvent(event);
        return;
    }
    if (p.type == NX_JOYSTICK) {
        if (stopPending || releasePending) return;
        event.x = p.payload[0] < 128 ? p.payload[0] : int(p.payload[0]) - 256;
        event.y = p.payload[1] < 128 ? p.payload[1] : int(p.payload[1]) - 256;
        if (event.x < -100 || event.x > 100 || event.y < -100 || event.y > 100) return;
        if (finalInterface || !connected() || status.state != NX_IDLE) return;
        if (!event.x && !event.y) {
            neutral(NX_JOYSTICK_RELEASE, now);
            return;
        }
        joystickEvent = event; joystickPending = true;
        joystickActive = event.x != 0 || event.y != 0; lastJoystick = now;
        return;
    }
    if (p.type == NX_JOYSTICK_RELEASE || p.type == NX_FREE_RELEASE) {
        neutral(event.type, now); releaseEvent = event; return;
    }
    if (p.type == NX_SET_CONFIG) {
        event.config.rpm = le16(p.payload);
        event.config.durationMs = le32(p.payload+2);
        event.config.intervalMs = le32(p.payload+6);
        event.config.lowTenths = le32(p.payload+10);
        event.config.highTenths = le32(p.payload+14);
        event.config.toleranceTenths = le16(p.payload+18);
    }
    if (p.type == NX_CONTEXT_STOP &&
        (!finalInterface || !connected() || event.argument != activePage || manualDestination >= 0 ||
         (activePage != Nextion::AUTO && activePage != Nextion::FREE &&
          activePage != Nextion::VISC && activePage != Nextion::ARDUINO && activePage != Nextion::REMOTE && activePage != Nextion::LABVIEW))) {
        c.result = NX_INVALID_ARGUMENT; c.ackPending = true; return;
    }
    if (stopRequest(p.type)) {
        enableArduinoTouch(false);
        // STOP invalida actuaciones pendientes, incluyendo un START ya leido sin ACK.
        if (finalInterface && activePage == Nextion::HOME) resetGear = true;
        eventCount = 0;
        manualDestination = -1;
        if (batch == CentralBatch) { batch = None; commandCount = commandIndex = 0; }
        for (int i = 0; i < 64; ++i) {
            if (&cache[i] != &c && cache[i].used && needsAck(cache[i].packet.type)) {
                if (cache[i].result < 0) cache[i].result = NX_BUSY;
                cache[i].ackPending = false; cache[i].retained = false;
            }
        }
        if (batch == AckBatch) { batch = None; commandCount = commandIndex = 0; }
        if (finalInterface) {
            pendingDone = false;
            for (int i = 0; i < 64; ++i) cache[i].donePending = false;
            if (batch == DoneBatch) { batch = None; commandCount = commandIndex = 0; }
        }
        neutral(NX_JOYSTICK_RELEASE, now);
        stopEvent = event; stopPending = true;
        return;
    }
    if (needsAck(p.type)) {
        if (!connected()) { c.result = NX_BUSY; c.ackPending = true; return; }
        if ((p.type == NX_CONFIG_ENTER && (!finalInterface || activePage != Nextion::HOME)) ||
            (p.type == NX_CONFIG_EXIT && (!finalInterface || activePage != Nextion::CONFIG))) {
            navigationRejected(p.type, p.sequence, "WRONG_PAGE", now);
            c.result = NX_INVALID_ARGUMENT; c.ackPending = true; return;
        }
        if (finalInterface && ((p.type == NX_MODE_REQUEST && event.argument == 1) ||
            p.type == NX_MANUAL_ACTION || p.type == NX_VISCOMETER_ACTION || p.type == NX_CONFIRM)) {
            c.result = NX_ROTATING_UNAVAILABLE;
            c.ackPending = true;
            return;
        }
        if (finalInterface && ((p.type == NX_MODE_REQUEST && (event.argument < 1 || (event.argument > 2 && !((event.argument==4 || event.argument==5) && activePage==Nextion::MODES)))) ||
            (p.type == NX_FREE_MODE_REQUEST && event.argument != 3) ||
            (p.type == NX_FREE_ACTION && (event.argument < 1 || event.argument > 7)) ||
            (p.type == NX_ARDUINO_ACTION && (activePage != Nextion::ARDUINO || event.argument < 3 || event.argument > 14)) ||
            (p.type == NX_AUTO_REQUEST && !((activePage == Nextion::AUTO && event.argument >= 1 && event.argument <= 7) ||
                                          (activePage == Nextion::MODES && event.argument == 4))) ||
            (p.type == NX_VISC_ARM && event.argument != Nextion::VISC) ||
            (p.type == NX_CALIBRATE && (event.argument < 1 || (event.argument > 2 && !(event.argument==4 && activePage==Nextion::MODES)))) ||
            ((p.type == NX_MOTOR_SWITCH || p.type == NX_MEASURE_MOTOR || p.type == NX_SPINDLE) &&
             (event.argument < 1 || event.argument > 3)) || (p.type == NX_MOTOR_SWITCH && p.payload[1] > 1))) {
            c.result = NX_INVALID_ARGUMENT; c.ackPending = true; return;
        }
        if ((p.type == NX_SELECT_SAMPLE && p.payload[0] > 1) ||
            (p.type == NX_SET_CONFIG && !validConfig(event.config))) {
            c.result = NX_INVALID_ARGUMENT; c.ackPending = true; return;
        }
        if (eventCount == 16) { c.result = NX_BUSY; c.ackPending = true; return; }
    }
    if (p.type == NX_CONFIG_ENTER) {
        if (gearCheck != NoGear || resetGear) {
            navigationRejected(p.type, p.sequence, "TOUCH_CHECK_BUSY", now);
            c.result = NX_BUSY; c.ackPending = true;
        } else {
            gearEvent = event;
            gearCheck = AskGearPage;
        }
        return;
    }
    requestSnapshot(p.type);
    queueEvent(event);
}
void NextionProtocol::tick(uint32_t now)
{
    parser.expire(now);
    if (phase == Online && (gearCheck == WaitGearPage || gearCheck == WaitGearX || gearCheck == WaitGearY) &&
        now - gearQueryAt >= 500) {
        fault(now, NavigationQueryTimeout); return;
    }
    if (!phaseAwaitingTx && phase == WaitAlive && now - phaseAt >= 1000) { fault(now, AliveTimeout); return; }
    if (!phaseAwaitingTx && phase == WaitRevision && now - phaseAt >= 1000) { fault(now, RevisionTimeout); return; }
    if (!phaseAwaitingTx && phase == WaitSession && now - phaseAt >= 1000) { fault(now, SessionTimeout); return; }
    if (!phaseAwaitingTx && phase == WaitConnection && now - phaseAt >= 1000) { fault(now, ConnectionTimeout); return; }
    if (!phaseAwaitingTx && phase == WaitStatusRevision && now - phaseAt >= 1000) { fault(now, StatusRevisionTimeout); return; }
    if (!phaseAwaitingTx && phase == WaitDataRevision && now - phaseAt >= 1000) { fault(now, DataRevisionTimeout); return; }
    if (phase != Offline && phase != Online && now - attemptAt >= 6000) {
        fault(now, NegotiationTimeout); return;
    }
    if (phase != Offline && now - lastRx >= 2000) { fault(now, RxTimeout); return; }
    if (phase == Online && !peerSeen && now - phaseAt >= 2000) { fault(now, PeerTimeout); return; }
    if (!phaseAwaitingTx && (phase == WaitPrime || phase == Announce || phase == StartAlive) && now - phaseAt > 500) {
        fault(now, PrimeTimeout); return;
    }
    if (joystickActive && now - lastJoystick >= 250) {
        ++reasonCounts[JoystickTimeout];
        trace(Trace::Timeout, now, JoystickTimeout);
        neutral(NX_JOYSTICK_TIMEOUT, now);
    }
    for (int i = 0; i < 64; ++i) {
        Cached &c = cache[i];
        if (c.used && needsAck(c.packet.type) && c.result < 0 && now - c.received >= 1500) {
            c.result = NX_ACK_TIMEOUT; c.ackPending = true;
            ++reasonCounts[AckTimeout];
            trace(Trace::Timeout, now, AckTimeout);
        }
    }
}
int NextionProtocol::find(const NextionEvent &event) const
{
    if (event.session != generation) return -1;
    for (int i = 0; i < 64; ++i) {
        if (cache[i].used && cache[i].packet.sequence == event.sequence &&
            cache[i].packet.type == event.type && cache[i].received == event.receivedMs) return i;
    }
    return -1;
}
bool NextionProtocol::read(NextionEvent &event, uint32_t now)
{
    tick(now);
    event = {}; event.session = generation; event.receivedMs = now;
    if (lostPending) { lostPending = false; event.type = NX_LINK_LOST; return true; }
    if (stopPending) {
        stopPending = false; event = stopEvent;
        // STOP se entrega aun si el ACK vencio: reducir actuacion sigue siendo necesario.
        return true;
    }
    if (pendingTouchOff) {
        const unsigned side = (pendingTouchOff & 1) ? 0 : 1;
        pendingTouchOff &= ~(1u << side);
        event = touchOff[side];
        return true;
    }
    if (releasePending) { releasePending = false; event = releaseEvent; return true; }
    if (syncPending) { syncPending = false; event.type = NX_SYNC_REQUIRED; return true; }
    while (eventCount) {
        event = events[0];
        memmove(events, events+1, sizeof(events[0]) * --eventCount);
        if (event.session != generation) continue;
        if (event.type == NX_ARDUINO_TOUCH && event.argument <= 4) {
            if (!touchEnabled || now - event.evidenceMs >= ARDUINO_TOUCH_MAX_AGE_MS) {
                if (event.argument <= 2) ack(event, NX_BUSY, now);
                continue;
            }
            if (event.argument >= 3) return true;
        }
        if (needsAck(event.type)) {
            int i = find(event);
            if (i < 0 || cache[i].result >= 0 || now - event.receivedMs >= 1500) continue;
        }
        return true;
    }
    if (joystickPending) {
        joystickPending = false;
        if (!finalInterface && connected() && status.state == NX_IDLE && now - lastJoystick < 250) {
            event = joystickEvent;
            return true;
        }
    }
    return false;
}
bool NextionProtocol::ack(const NextionEvent &event, NextionResult result, uint32_t now)
{
    if (phase != Online || result < NX_OK || result > NX_PROTOCOL_ERROR || !needsAck(event.type)) return false;
    int i = find(event);
    if (i < 0 || cache[i].result >= 0 || now - event.receivedMs >= 1500) return false;
    cache[i].result = result; cache[i].ackPending = true;
    cache[i].retained = result == NX_OK && (event.type == NX_MANUAL_ACTION || event.type == NX_FREE_ACTION ||
        event.type == NX_AUTO_REQUEST || event.type == NX_VISCOMETER_ACTION || stopRequest(event.type) || motorRequest(event.type));
    return true;
}
bool NextionProtocol::setStatus(const NextionStatus &value, uint32_t now)
{
    if (value.sample < NX_LOW || value.sample > NX_HIGH || value.state < NX_IDLE ||
        value.state > NX_DISCONNECTED || value.error < NX_OK || value.error > NX_PROTOCOL_ERROR ||
        !validViscosity(value.viscosity)) return false;
    if (value.sample != status.sample) { scaleAt = now; graphPending = false; clearPending = true; }
    if (value.state != NX_IDLE && joystickActive) neutral(NX_JOYSTICK_RELEASE, now);
    status = value; haveStatus = statusDirty = true;
    return true;
}
bool NextionProtocol::setState(NextionState value, uint32_t now)
{
    NextionStatus s = status; s.state = value; return setStatus(s, now);
}
bool NextionProtocol::setSample(NextionSample value, uint32_t now)
{
    NextionStatus s = status; s.sample = value; return setStatus(s, now);
}
bool NextionProtocol::setViscosity(int32_t value)
{
    if (!validViscosity(value)) return false;
    status.viscosity = value; viscosityDirty = true; return true;
}
bool NextionProtocol::setError(NextionResult value)
{
    if (value < NX_OK || value > NX_PROTOCOL_ERROR) return false;
    status.error = value; statusDirty = haveStatus; return true;
}
bool NextionProtocol::setConfig(const NextionConfig &value, uint32_t now)
{
    if (!validConfig(value)) return false;
    if (!haveConfig || !sameConfig(config, value)) {
        revision = increment(revision); scaleAt = now;
        graphPending = false; clearPending = true;
    }
    config = value; haveConfig = configDirty = true; return true;
}
bool NextionProtocol::setHistory(const NextionHistory &value)
{
    for (int i = 0; i < 3; ++i)
        if (!validViscosity(value.low[i]) || !validViscosity(value.high[i])) return false;
    history = value; haveHistory = historyDirty = true; return true;
}
bool NextionProtocol::addPoint(int32_t value, uint32_t now, bool retained)
{
    if (!connected() || (activePage != Nextion::LIVE && !(finalInterface && retained && activePage == Nextion::VISC)) ||
        value < 0 || (!finalInterface && !validViscosity(value))) return false;
    if (finalInterface && (graphPending || (!retained && (!telemetry.source || !telemetry.valid)))) return false;
    retainedPoint=retained;
    graphValue = value; graphPending = true; graphAt = now; return true;
}
bool NextionProtocol::clearGraph(int lowCp,int highCp)
{
    if (!connected() || (activePage != Nextion::LIVE && !(finalInterface && activePage == Nextion::VISC)) ||
        lowCp < 0 || highCp <= lowCp) return false;
    if (lowCp!=graphLowCp || highCp!=graphHighCp) telemetryDirty=haveTelemetry;
    graphLowCp=lowCp; graphHighCp=highCp;
    clearPending = true; graphPending = false; return true;
}
void NextionProtocol::beginBatch(Batch kind)
{
    if (batch == ClassificationBatch) classificationPending = true;
    batch = kind; commandCount = commandIndex = 0;
}
void NextionProtocol::command(const char *name, int32_t value)
{
    snprintf(commands[commandCount++], sizeof(commands[0]), "%s=%ld", name, long(value));
}
void NextionProtocol::finishBatch(uint32_t now)
{
    if (batch == StatusBatch) { statusSent = true; scaleAt = now; }
    if (batch == ConfigBatch) { configSent = true; scaleAt = now; }
    if (batch == HistoryBatch) historySent = true;
    if (batch == ViscosityBatch || batch == StatusBatch) lastViscosity = now;
    batch = None; commandCount = commandIndex = 0;
}
bool NextionProtocol::nextCommand(char *out, size_t capacity, uint32_t now)
{
    if (!out || capacity < (finalInterface ? sizeof(commands[0]) : 64)) return false;
    tick(now);
    // Tambien conservar el latido mientras esperamos las confirmaciones get.
    if (phase >= WaitConnect && phase <= Online && batch != AckBatch && now - lastAlive >= 500) {
        alive = increment(alive); lastAlive = now;
        snprintf(out, capacity, "alive=%lu", (unsigned long)alive); return true;
    }
    if (phase == Online && touchEnabled && activePage == Nextion::ARDUINO &&
        (!touchProofs[0] || now - touchSentAt >= ARDUINO_TOUCH_PROOF_PERIOD_MS)) {
        if (!touchSerial) touchSerial = uint16_t(esp_random());
        if (!++touchSerial) ++touchSerial;
        touchProofs[1] = touchProofs[0]; touchIssued[1] = touchIssued[0];
        touchProofs[0] = touchSerial; touchIssued[0] = touchSentAt = now;
        snprintf(out, capacity, "pArduino.nHoldProof.val=%u", unsigned(touchSerial));
        return true;
    }
    switch (phase) {
    case Offline: return false;
    case BlockScreen: {
        // Un reinicio del central no reinicia la pantalla. Borrar solicitudes
        // y arrastre de la sesion anterior antes de volver a habilitarla.
        static const char *resetCommands[] = {
            "session=0", "runState=7", "pending=0", "req=0",
            "ackSeq=-1", "dragOn=0", "jx=0", "jy=0"
        };
        // La sesion anterior ya no puede recibir ACK/DONE validos. Descartar su
        // espera local evita dejar hold/opWait bloqueados tras reiniciar solo ESP32.
        static const char *finalReset[] = {
            "mMask=0", "mJoy=0", "mCap=0", "mSess=0", "mBt=0", "mState=0",
            "uiMask=0", "session=0", "allowJoy=0", "allowMan=0", "allowAuto=0", "allowAux=0", "allowMode=0",
            "runState=7", "ready=0", "dragOn=0", "joyWas=1", "jx=0", "jy=0",
            "req=0", "pending=0", "opWait=0", "hold=0", "stopWait=0",
            "ackSeq=-1", "doneSeq=-1", "notice=0", "rx=0"
        };
        // joyWas=1 deja que Manual_timer restaure sus tsw al cancelar el arrastre.
        strcpy(out, finalInterface ? finalReset[blockStep++] : resetCommands[blockStep++]);
        int count = finalInterface ? int(sizeof(finalReset) / sizeof(finalReset[0])) : int(sizeof(resetCommands) / sizeof(resetCommands[0]));
        if (blockStep == count) setPhase(AskAlive, now);
        return true;
    }
    case AskAlive:
        strcpy(out, "get alive"); setPhase(WaitAlive, now); phaseAwaitingTx = true; return true;
    case AskRevision:
        strcpy(out, "get cfgRev"); setPhase(WaitRevision, now); phaseAwaitingTx = true; return true;
    case AskStatusRevision:
        strcpy(out, "get statusRev"); setPhase(WaitStatusRevision, now); phaseAwaitingTx = true; return true;
    case AskDataRevision:
        strcpy(out, "get dataRev"); setPhase(WaitDataRevision, now); phaseAwaitingTx = true; return true;
    case WaitAlive: case WaitRevision: case WaitSession: case WaitConnection:
    case WaitStatusRevision: case WaitDataRevision: return false;
    case PrimeAlive:
        // Con session=0, este cambio permite al timer HMI sacar age de 20.
        alive = increment(alive);
        snprintf(out, capacity, "alive=%lu", (unsigned long)alive);
        lastAlive = now; setPhase(WaitPrime, now); phaseAwaitingTx = true; return true;
    case WaitPrime:
        // >= un tick completo de 100 ms despues de transmitir el cebado.
        if (!phaseAwaitingTx && now - phaseAt >= 150) setPhase(Announce, now);
        return false;
    case Announce:
        snprintf(out, capacity, "session=%lu", (unsigned long)generation);
        setPhase(StartAlive, now); return true;
    case StartAlive:
        alive = increment(alive);
        snprintf(out, capacity, "alive=%lu", (unsigned long)alive);
        lastAlive = now; setPhase(WaitConnect, now); phaseAwaitingTx = true; return true;
    case WaitConnect:
        if (!phaseAwaitingTx && now - phaseAt >= 150) setPhase(AskSession, now);
        return false;
    case AskSession:
        strcpy(out, "get session"); setPhase(WaitSession, now); phaseAwaitingTx = true; return true;
    case AskConnection:
        strcpy(out, "get conn"); setPhase(WaitConnection, now); phaseAwaitingTx = true; return true;
    case Online: break;
    }
    if (finalInterface && batch != AckBatch) {
        if (nextGearCommand(out, now)) return true;
    }
    if (finalInterface) return nextFinalCommand(out, capacity, now);
    // Los lotes se conservan. Solo el latido puede interrumpir config/historial.
    if (batch == None) {
        int selected = -1;
        for (int i = 0; i < 64; ++i) {
            if (cache[i].used && cache[i].ackPending && now - cache[i].received < 3000) {
                if (selected < 0 || stopRequest(cache[i].packet.type)) selected = i;
                if (stopRequest(cache[i].packet.type)) break;
            }
        }
        if (selected >= 0) {
            Cached &c = cache[selected]; c.ackPending = false;
            beginBatch(AckBatch);
            if (c.result != NX_OK) command("errCode", c.result);
            command("ackResult", c.result); command("ackSeq", c.packet.sequence);
        } else if (statusDirty && haveStatus) {
            statusDirty = viscosityDirty = false; beginBatch(StatusBatch);
            command("sample", status.sample); command("runState", status.state);
            command("visc", status.viscosity); command("errCode", status.error); command("dirty", 1);
        } else if (configDirty && haveConfig) {
            configDirty = false; beginBatch(ConfigBatch);
            command("rpmSet", config.rpm); command("timeSet", config.durationMs / 1000);
            command("dtSet", config.intervalMs / 100); command("refLow", config.lowTenths / 10);
            command("refHigh", config.highTenths / 10); command("tolSet", config.toleranceTenths / 10);
            command("cfgRev", revision);
        } else if (historyDirty && haveHistory) {
            historyDirty = false; beginBatch(HistoryBatch);
            for (int i = 0; i < 3; ++i) {
                char name[8]; snprintf(name, sizeof(name), "low%d", i+1); command(name, history.low[i]);
            }
            for (int i = 0; i < 3; ++i) {
                char name[8]; snprintf(name, sizeof(name), "high%d", i+1); command(name, history.high[i]);
            }
            command("dirty", 1);
        } else if (viscosityDirty && now - lastViscosity >= 200) {
            viscosityDirty = false; beginBatch(ViscosityBatch);
            command("visc", status.viscosity); command("dirty", 1);
        }
    }
    if (batch != None) {
        strcpy(out, commands[commandIndex++]);
        if (commandIndex == commandCount) finishBatch(now);
        return true;
    }
    if (connected() && activePage == 2 && now - scaleAt >= 150) {
        if (clearPending) {
            clearPending = false; scaleAt = now;
            strcpy(out, "cle 4,0"); return true;
        }
        if (graphPending && now - lastPlot >= 200) {
            const uint32_t reference = status.sample == NX_LOW ? config.lowTenths : config.highTenths;
            const int64_t denominator = int64_t(reference) * 2;
            int64_t y = (int64_t(graphValue) * 89 + denominator/2) / denominator;
            if (y > 89) y = 89;
            snprintf(out, capacity, "add 4,0,%d", int(y));
            graphPending = false; lastPlot = now; return true;
        }
    }
    return false;
}

bool NextionProtocol::setCentralStatus(const NextionCentralStatus &value)
{
    if (!finalInterface || value.mode < 0 || value.mode == 1 || value.mode > 5 || value.state < NX_IDLE ||
        value.state > NX_DISCONNECTED || value.side < 0 || value.side > 2) return false;
    if (batch == CentralBatch) { batch = None; commandCount = commandIndex = 0; }
    central = value; haveCentral = centralDirty = true;
    return true;
}

bool NextionProtocol::setFreeStatus(bool bluetooth, uint8_t state, const char* text,
                                   uint8_t mask, bool joystick)
{
    if (!finalInterface || state > 3 || mask > 127 || !text || strnlen(text, sizeof(freeText)) >= sizeof(freeText))
        return false;

    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(text); *p; ++p)
        if (*p < 32 || *p == 127 || *p == 255 || *p == '"' || *p == '\\') return false;

    if (bluetooth == freeBluetooth && state == freeState && mask == freeMask && joystick == freeJoystick) {
        if (strcmp(text,freeText)) {
            strcpy(freeText,text);
            freeTextDirty=true;
        }
        return true;
    }

    freeBluetooth = bluetooth;
    freeState = state;
    freeMask = mask;
    manualViewDirty = true;
    freeJoystick = joystick;
    strcpy(freeText, text);
    centralDirty = haveCentral;
    if (batch == CentralBatch) { batch = None; commandCount = commandIndex = 0; }
    return true;
}

void NextionProtocol::discardTouches(unsigned side)
{
    int kept = 0;
    for (int i = 0; i < eventCount; ++i) {
        const auto& e = events[i];
        if (e.type == NX_ARDUINO_TOUCH && unsigned(e.argument - 1) % 2 == side) {
            if (e.argument <= 2) {
                const int index = find(e);
                if (index >= 0) { cache[index].result = NX_BUSY; cache[index].ackPending = true; }
            }
        } else events[kept++] = e;
    }
    eventCount = kept;
}

void NextionProtocol::enableArduinoTouch(bool enable)
{
    if (touchEnabled == enable) return;
    touchEnabled = enable;
    touchProofs[0] = touchProofs[1] = 0;
    if (!enable) { discardTouches(0); discardTouches(1); }
}

void NextionProtocol::setArduinoView(bool present, uint16_t known, uint16_t on, uint16_t requested,
                                    const char* connection, const char* feedback)
{
    if (!present || activePage != Nextion::ARDUINO || !connected()) {
        arduinoView = false;
        if (batch == ArduinoViewBatch) finishBatch(0);
        return;
    }
    arduinoDirty |= (arduinoKnown ^ known) | (arduinoOn ^ on) | (arduinoRequested ^ requested);
    if (strcmp(arduinoConnection, connection)) {
        snprintf(arduinoConnection, sizeof(arduinoConnection), "%s", connection);
        arduinoDirty |= 0x1000;
        if (batch == ArduinoViewBatch) {
            finishBatch(0);
            arduinoDirty = 0x3fff;
        }
    }
    if (strcmp(arduinoFeedback, feedback)) {
        snprintf(arduinoFeedback, sizeof(arduinoFeedback), "%s", feedback);
        arduinoDirty |= 0x2000;
    }
    if (!arduinoView) {
        arduinoDirty = 0x3fff;
        if (batch == ManualViewBatch) finishBatch(0);
    }
    arduinoView = true;
    arduinoKnown = known;
    arduinoOn = on;
    arduinoRequested = requested;
}

bool NextionProtocol::setTelemetry(const NextionTelemetry &value)
{
    if (!finalInterface || value.viscosity < -1 || value.rpm < -1 ||
        value.temperature == INT32_MIN ||
        strnlen(value.remote, sizeof(value.remote)) >= sizeof(value.remote)) return false;
    for (const unsigned char *p = reinterpret_cast<const unsigned char *>(value.remote); *p; ++p)
        if (*p < 32 || *p == 127 || *p == 255 || *p == '"' || *p == '\\') return false;
    newSample = newSample || (value.sample != 0 && value.sample != telemetry.sample);
    telemetry = value; haveTelemetry = telemetryDirty = true;
    if (!retainedPoint && (!value.source || !value.valid)) graphPending = false;
    return true;
}
void NextionProtocol::setProductColor(const ColorData& sample)
{
    const Color color = sample.valid ? sample.color : Color::UNKNOWN;
    const ViscosityType type = sample.valid ? sample.viscosityType : ViscosityType::INVALID;
    if (color == productColor && type == productType) return;
    productColor = color;
    productType = type;
    productColorDirty = true;
}

bool NextionProtocol::complete(const NextionEvent &event, NextionResult result)
{
    if (!finalInterface || phase != Online || event.session != generation ||
        (event.type != NX_MANUAL_ACTION && event.type != NX_FREE_ACTION && event.type != NX_AUTO_REQUEST &&
         !stopRequest(event.type) && event.type != NX_VISCOMETER_ACTION && !motorRequest(event.type)) ||
        result < NX_OK || result > NX_PROTOCOL_ERROR) return false;
    if (pendingDone && (doneEvent.sequence != event.sequence || doneEvent.receivedMs != event.receivedMs)) return false;
    int index = find(event);
    if (index < 0 || cache[index].result != NX_OK) return false;
    if (cache[index].doneResult >= 0) return cache[index].doneResult == result;
    cache[index].doneResult = result;
    cache[index].retained = false;
    doneEvent = event; completionResult = result; pendingDone = true;
    centralDirty = haveCentral;
    return true;
}
void NextionProtocol::setClassification(uint8_t section1, uint8_t section2, uint8_t section3)
{
    uint8_t values[] = {section1, section2, section3};
    for (auto &value : values) if (value > 3) value = 3;
    if (memcmp(sections, values, sizeof(sections)) == 0) return;
    memcpy(sections, values, sizeof(sections));
    classificationPending = true;
}
void NextionProtocol::configurationPage(int destination)
{
    if (destination == activePage || destination == configurationDestination) return;
    manualDestination = -1;
    configurationDestination = destination;
    configurationNavigationAt = 0;
}

void NextionProtocol::setAutomaticView(const char* text, bool interlock, const char slots[4], int selected)
{
    if (strcmp(text, autoText_)) {
        snprintf(autoText_, sizeof(autoText_), "%s", text);
        autoDirty_ |= 1;
    }
    if (interlock != autoInterlock_) autoDirty_ |= 0x3e;
    for (unsigned i = 0; i < 4; ++i) {
        if (slots[i] != autoSlots_[i] || (int(i) == selected) != (int(i) == autoSelected_))
            autoDirty_ |= 4u << i;
        autoSlots_[i] = slots[i];
    }
    autoInterlock_ = interlock;
    autoSelected_ = selected;
}

void NextionProtocol::labViewStatus(const char* text)
{
    if (!strcmp(text, labViewText)) return;
    snprintf(labViewText, sizeof(labViewText), "%s", text);
    labViewTextDirty = true;
}

void NextionProtocol::configurationStatus(const char* text)
{
    if (strcmp(configurationText, text) == 0) return;
    snprintf(configurationText, sizeof(configurationText), "%s", text);
    configurationTextDirty = true;
}

namespace {
constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t(r >> 3) << 11) | (uint16_t(g >> 2) << 5) | (b >> 3);
}

uint16_t productBackground(Color color)
{
    switch (color) {
    case Color::RED:    return rgb565(198, 40, 40);
    case Color::BLUE:   return rgb565(22, 69, 166);
    case Color::GREEN:  return rgb565(71, 184, 102);
    case Color::YELLOW: return rgb565(255, 212, 71);
    case Color::ORANGE: return rgb565(255, 138, 54);
    case Color::WHITE:  return rgb565(255, 255, 255);
    case Color::BLACK:  return 0;
    default:            return rgb565(49, 55, 61);
    }
}
}

bool NextionProtocol::nextFinalCommand(char *out, size_t capacity, uint32_t now)
{
    // Nextion can execute "page" before we receive its new page ID.
    const bool pageReady = configurationDestination < 0;

    if (batch == ArduinoViewBatch && (stopPending || activePage != Nextion::ARDUINO)) {
        finishBatch(now);
        arduinoDirty = 0x3fff;
    }

    if (batch == ProductColorBatch && (productColorDirty || stopPending || !pageReady)) {
        finishBatch(now);
        productColorDirty = true;
    }

    // Los lotes existentes pueden reemplazar al de clasificación entre comandos.
    if (batch == None || batch == ClassificationBatch) {
        int selected = -1;
        for (int i = 0; i < 64; ++i) {
            if (cache[i].used && cache[i].ackPending && now - cache[i].received < 3000) {
                if (selected < 0 || stopRequest(cache[i].packet.type)) selected = i;
                if (stopRequest(cache[i].packet.type)) break;
            }
        }
        if (selected >= 0) {
            Cached &item = cache[selected]; item.ackPending = false;
            if (item.result!=NX_OK && (item.packet.type==NX_CALIBRATE || item.packet.type==NX_MEASURE_MOTOR))
                manualViewDirty=true; // Replace the local pending label on a rejected procedure request.
            beginBatch(AckBatch);
            command("ackResult", item.result); command("ackSeq", item.packet.sequence);
        } else if (connected() && !stopPending && configurationDestination >= 0 &&
                   (!configurationNavigationAt || now - configurationNavigationAt >= 500)) {
            strcpy(out, configurationDestination == Nextion::CONFIG ? "page pConfig" : "page pHome");
            configurationNavigationAt = now;
            return true;
        } else if (connected() && !stopPending && pageReady &&
                   manualDestination >= 0 && (manualDestination != Nextion::MODES || (!pendingDone && !centralDirty)) &&
                   (!manualNavigationAt || now - manualNavigationAt >= 500)) {
            const int destination = manualDestination;
            manualNavigationAt = now;
            manualSubpage = destination == Nextion::FREE ? -1 : destination;
            strcpy(out, destination == Nextion::VISC ? "page pVisc" :
                        destination == Nextion::ARDUINO ? "page pArduino" :
                        destination == Nextion::REMOTE ? "page pRemote" :
                        destination == Nextion::LABVIEW ? "page pLabView" :
                        destination == Nextion::MODES ? "page pMode" : "page pFree");
            return true;
        } else if (connected() && !stopPending && pageReady && activePage == Nextion::LABVIEW && labViewTextDirty) {
            labViewTextDirty = false;
            snprintf(out, capacity, "pLabView.tStatus.txt=\"%s\"", labViewText);
            return true;
        } else if (connected() && !stopPending && pageReady && activePage == Nextion::CONFIG && configurationTextDirty) {
            configurationTextDirty = false;
            snprintf(out, capacity, "tStatus.txt=\"%s\"", configurationText);
            return true;
        } else if (connected() && !stopPending && arduinoView &&
                   activePage == Nextion::ARDUINO && arduinoDirty) {
            beginBatch(ArduinoViewBatch);
            if (arduinoDirty & 0x1000)
                snprintf(commands[commandCount++], sizeof(commands[0]), "pArduino.tConn.txt=\"%s\"", arduinoConnection);
            if (arduinoDirty & 0x2000)
                snprintf(commands[commandCount++], sizeof(commands[0]), "pArduino.tState.txt=\"%s\"", arduinoFeedback);
            static const char* const labels[] = {"LEFT", "RIGHT", "INITIAL READY", "MEAS. DONE",
                "FAN", "PUMP", "HIGH", "LOW", "WASTE", "HIGH", "MEDIUM", "WASTE"};
            for (unsigned i = 0; i < 12; ++i) {
                const unsigned bit = 1U << i;
                if (!(arduinoDirty & bit)) continue;
                const char* label = arduinoRequested & bit ? "REQ" : !(arduinoKnown & bit) ? "?" :
                                    i >= 6 && i <= 8 ? (arduinoOn & bit ? "SET" : "-") :
                                    arduinoOn & bit ? "ON" : "OFF";
                snprintf(commands[commandCount++], sizeof(commands[0]),
                         "pArduino.bIo%u.txt=\"%s %s\"", i + 1, labels[i], label);
            }
            arduinoDirty = 0;
        } else if (connected() && manualViewDirty &&
                   (activePage == Nextion::VISC || (activePage == Nextion::ARDUINO && !arduinoView))) {
            manualViewDirty = false;
            beginBatch(ManualViewBatch);
            const char* page = activePage == Nextion::VISC ? "pVisc" : "pArduino";
            snprintf(commands[commandCount++], sizeof(commands[0]), "%s.tState.txt=\"%s\"", page, freeText);
            if (activePage == Nextion::VISC) {
                command("mMotor", 0);
                snprintf(commands[commandCount++],sizeof(commands[0]),"bArm.txt=\"%s\"",
                         softwareMotorMask & 2 ? "ARMED" : "ARM");
                command("mChoice",(softwareMotorMask >> 4) & 3);
                for (unsigned i = 0; i < 3; ++i) {
                    const char* label = motorStates[i] == 1 ? "ON" : motorStates[i] == 0 ? "OFF" :
                                        motorStates[i] == -3 ? "PENDING" : "UNKNOWN";
                    snprintf(commands[commandCount++], sizeof(commands[0]), "pVisc.bM%u.txt=\"%s\"", i + 1, label);
                }
                command("mMotor", freeState == Nextion::FREE_READY && manualContext() ? motorMask | ((softwareMotorMask & 1) << 8) : 0);
            }
        } else if (centralDirty && haveCentral) {
            centralDirty = false; beginBatch(CentralBatch);
            command("mMask", 0); command("mJoy", 0);
            bool support = sessionConfirmed && peerSeen;
            command("mCap", support ? 3 : 0);
            command("mSess", support ? generation : 0);
            command("mBt", freeBluetooth); command("mState", freeState);
            snprintf(commands[commandCount++], sizeof(commands[0]), "pFree.tState.txt=\"%s\"", freeText);
            // Retirar solo permisos revocados. Un cero transitorio cancela dragOn
            // en el timer de la HMI incluso al reenviar el mismo estado Manual.
            if (!central.allowJoy) command("allowJoy", 0);
            if (!central.allowManual) command("allowMan", 0);
            if (!central.allowAuto) command("allowAuto", 0);
            if (!central.allowAux) command("allowAux", 0);
            if (!central.allowMode) command("allowMode", 0);
            command("mode", central.mode); command("runState", central.state);
            command("centralBusy", central.busy); command("confirmedSide", central.side);
            if (ledSent != 0) command("vaLedState", 0);
            command("uiMask", central.uiMask);
            command("allowMode", central.allowMode); command("allowJoy", central.allowJoy);
            command("allowMan", central.allowManual); command("allowAuto", central.allowAuto);
            command("allowAux", central.allowAux);
            bool freeReady = support && central.mode == 3 && central.state == NX_IDLE &&
                             !central.busy && freeState == 1;
            command("mMask", freeReady ? (freeMask & (freeBluetooth ? 0x7f : 0x63)) : 0);
            command("mJoy", freeReady && freeJoystick);
            statusRevision = increment(statusRevision);
            command("mRev", statusRevision); command("statusRev", statusRevision);
        } else if (pendingDone) {
            pendingDone = false; beginBatch(DoneBatch);
            command("doneResult", completionResult); command("doneSeq", doneEvent.sequence);
            statusRevision = increment(statusRevision); command("statusRev", statusRevision);
        } else {
            for (int i = 0; i < 64; ++i) {
                Cached &item = cache[i];
                if (!item.used || !item.donePending || now - item.received >= 3000) continue;
                item.donePending = false; beginBatch(DoneBatch);
                command("doneResult", item.doneResult); command("doneSeq", item.packet.sequence);
                break;
            }
            if (batch == None && connected() && pageReady && manualDestination < 0 && !stopPending &&
                activePage == Nextion::AUTO && autoDirty_) {
                unsigned field = 0;
                while (!(autoDirty_ & (1u << field))) ++field;
                autoDirty_ &= ~(1u << field);
                if (field == 0) {
                    snprintf(out, capacity, "pAuto.tState.txt=\"%s\"", autoText_);
                } else if (field == 1) {
                    snprintf(out, capacity, "pAuto.bStrategy.txt=\"%s\"", autoInterlock_ ? "INTERLOCK" : "ONE CYCLE");
                } else {
                    const int i = int(field) - 2;
                    const char side = autoSlots_[i];
                    const char* label = side == 'l' ? "L LOCK" : side == 'r' ? "R LOCK" :
                                        side == 'L' ? "LEFT" : side == 'R' ? "RIGHT" : "-";
                    snprintf(out, capacity, "pAuto.bQ%d.txt=\"%s%s\"", i + 1,
                             i == autoSelected_ ? ">" : "", label);
                }
                return true;
            }
            if (batch == None && connected() && pageReady && !stopPending && freeTextDirty) {
                freeTextDirty=false;
                const char* panel = activePage==Nextion::FREE ? "pFree" : activePage==Nextion::VISC ? "pVisc" :
                                    activePage==Nextion::ARDUINO && !arduinoView ? "pArduino" : nullptr;
                if (panel) {
                    snprintf(out,capacity,"%s.tState.txt=\"%s\"",panel,freeText);
                    return true;
                }
            }
            // A new acquisition with identical display values still refreshes native dataAge.
            if (batch==None && haveTelemetry && !telemetryDirty && newSample && now-lastTelemetry>=250) {
                newSample=false; lastTelemetry=now; dataRevision=increment(dataRevision);
                snprintf(out,capacity,"dataRev=%lu",(unsigned long)dataRevision);
                return true;
            }
            if (batch == None && connected() && pageReady && manualDestination<0 && !stopPending &&
                (activePage == Nextion::LIVE || activePage == Nextion::VISC)) {
                const int waveform=activePage==Nextion::LIVE ? 4 : 21;
                if (clearPending) { clearPending=false; snprintf(out,capacity,"cle %d,255",waveform); return true; }
                if (graphPending && !retainedPoint && now - graphAt >= 2000) graphPending = false;
                if (graphPending && !(telemetryDirty && now-lastTelemetry>=250)) {
                    const int height=activePage==Nextion::LIVE ? 112 : 38;
                    const int64_t span=10LL*(graphHighCp-graphLowCp);
                    const int64_t offset=std::clamp<int64_t>(graphValue-10LL*graphLowCp,0,span);
                    snprintf(out,capacity,"add %d,0,%d",waveform,int((offset*height+span/2)/span));
                    graphPending = false;
                    return true;
                }
            }
            if ((batch == None || batch == ClassificationBatch) && telemetryDirty && haveTelemetry &&
                now - lastTelemetry >= 250) {
                telemetryDirty = false; lastTelemetry = now; beginBatch(TelemetryBatch);
                command("visc", telemetry.viscosity); command("rpmNow", telemetry.rpm);
                command("temp", telemetry.temperature);
                command("source", telemetry.source); command("dataValid", telemetry.archived ? 2 : int(telemetry.valid));
                command("remoteValid", telemetry.remoteValid);
                snprintf(commands[commandCount++], sizeof(commands[0]), "pMeasure.tHigh1.txt=\"%s\"", (telemetry.archived || telemetry.remoteValid) ? telemetry.remote : "NO DATA");
                if (activePage==Nextion::VISC) {
                    char reading[48]="-- cP";
                    if ((telemetry.archived || telemetry.valid) && telemetry.viscosity>=0) {
                        const char* prefix=telemetry.archived ? "FINAL " : "";
                        snprintf(reading,sizeof(reading),"%s%d.%d cP %s",prefix,int(telemetry.viscosity/10),
                                 int(telemetry.viscosity%10),telemetry.measured);
                    }
                    snprintf(commands[commandCount++],sizeof(commands[0]),"tReading.txt=\"%s\"",reading);
                }
                if (activePage==Nextion::LIVE) {
                    snprintf(commands[commandCount++],sizeof(commands[0]),"t4.txt=\"125 ms/px | %d-%d cP\"",graphLowCp,graphHighCp);
                    for (unsigned i=0;i<3;++i)
                        snprintf(commands[commandCount++],sizeof(commands[0]),"r%u.txt=\"%s\"",i+1,telemetry.speeds[i]);
                    snprintf(commands[commandCount++],sizeof(commands[0]),"tTarget.txt=\"%s\"",telemetry.measured);
                    if (telemetry.spindle)
                        snprintf(commands[commandCount++],sizeof(commands[0]),"tHigh1.txt=\"SPINDLE %u - LIVE\"",telemetry.spindle);
                }
                // Redibujar campos vencidos sin rejuvenecer dataAge/dataRev.
                command("dirty", 1);
                if (newSample) {
                    dataRevision = increment(dataRevision); command("dataRev", dataRevision);
                    newSample = false;
                }
            }
        }
    }
    if (batch == None && connected() && pageReady && activePage == Nextion::LIVE &&
        !stopPending && productColorDirty && now - lastProductColor >= 250) {
        productColorDirty = false;
        lastProductColor = now;
        beginBatch(ProductColorBatch);
        const bool light = productColor == Color::GREEN || productColor == Color::YELLOW ||
                           productColor == Color::ORANGE || productColor == Color::WHITE;
        command("tCat.bco", productBackground(productColor));
        command("tCat.pco", light ? 0 : 65535);
        snprintf(commands[commandCount++], sizeof(commands[0]), "tCat.txt=\"%s\"", viscosityTypeName(productType));
    }
    if (batch == None && classificationPending && sessionConfirmed && peerSeen && !stopPending) {
        beginBatch(ClassificationBatch);
        command("vaSection1", sections[0]);
        command("vaSection2", sections[1]);
        command("vaSection3", sections[2]);
        classificationPending = false;
    }
    if (batch == None || (batch == ClassificationBatch && stopPending)) return false;
    strcpy(out, commands[commandIndex++]);
    if (commandIndex == commandCount) {
        if (batch == CentralBatch) statusSent = true;
        batch = None; commandCount = commandIndex = 0;
    }
    return true;
}

} // namespace nextion_detail

// API cooperativa: UART y protocolo se atienden exclusivamente desde update().
using namespace nextion_detail;

uint32_t Nextion::now() { return uint32_t(esp_timer_get_time()/1000); }

bool Nextion::setup(uart_port_t port, gpio_num_t tx, gpio_num_t rx, int baud)
{
    if(initialized_ || baud!=9600 || port<=UART_NUM_0 || port>=UART_NUM_MAX ||
       !GPIO_IS_VALID_OUTPUT_GPIO(tx) || !GPIO_IS_VALID_GPIO(rx) || tx==rx ||
       uart_is_driver_installed(port)) return false;
    uart_config_t config={};
    config.baud_rate=baud; config.data_bits=UART_DATA_8_BITS;
    config.parity=UART_PARITY_DISABLE; config.stop_bits=UART_STOP_BITS_1;
    config.flow_ctrl=UART_HW_FLOWCTRL_DISABLE; config.source_clk=UART_SCLK_DEFAULT;
    if(uart_param_config(port,&config)!=ESP_OK ||
       uart_set_pin(port,tx,rx,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)!=ESP_OK) return false;
    // TX buffer suficientemente grande para un comando; no usar tiempos estimados.
    if(uart_driver_install(port,2048,256,20,&uartEvents_,0)!=ESP_OK) return false;
    port_=port; initialized_=true; lastUpdate_=now();
    protocol_.useFinalInterface(true);
    safeView();
    ESP_LOGI("Nextion","UART%d TX%d RX%d 9600 8N1; 9 pages, 3 modes",int(port),int(tx),int(rx));
    return true;
}

void Nextion::safeView()
{
    status_={}; status_.state=NX_DISCONNECTED;
    telemetry_={};
    protocol_.setFreeStatus(false, FREE_UNAVAILABLE, "Nextion disconnected.");
    syncView(); publishTelemetry();
}
void Nextion::syncView()
{
    protocol_.setCentralStatus(status_);
}
void Nextion::inspectFault()
{
    auto d=protocol_.diagnostics();
    if(d.invalidations==invalidations_)return;
    invalidations_=d.invalidations;
    lostPending_=true; releasePending_=true;
    readyPending_=announced_=false;
    safeView();
    ESP_LOGW("Nextion","Link invalidated: %s",NextionProtocol::reasonName(d.lastReason));
}
bool Nextion::connected() const { return initialized_ && announced_ && protocol_.connected(); }
const char* Nextion::phase() const { return NextionProtocol::phaseName(protocol_.diagnostics().phase); }
const char* Nextion::lastError() const { return NextionProtocol::reasonName(protocol_.diagnostics().lastReason); }

void Nextion::update()
{
    if(!initialized_)return;
    uint32_t t=now();
    // Un loop detenido no puede aceptar bytes acumulados como un gesto reciente.
    if(t-lastUpdate_>=250) {
        uart_flush_input(port_); xQueueReset(uartEvents_);
        protocol_.fault(t,NextionProtocol::RxTimeout);
    }
    lastUpdate_=t;
    uart_event_t event;
    bool error=false;
    while(xQueueReceive(uartEvents_,&event,0)==pdTRUE) {
        if(event.type==UART_FIFO_OVF || event.type==UART_BUFFER_FULL ||
           event.type==UART_PARITY_ERR || event.type==UART_FRAME_ERR || event.type==UART_BREAK) error=true;
    }
    if(error) {
        uart_flush_input(port_); xQueueReset(uartEvents_);
        protocol_.fault(t,NextionProtocol::UartRead);
    }
    // Iniciar esperas de negociacion al completar TX, nunca por una estimacion de baud.
    if(txPending_ && uart_wait_tx_done(port_,0)==ESP_OK) {
        protocol_.transmitted(transmitted_,t); txPending_=false;
    }
    inspectFault();
    uint8_t bytes[128];
    for(unsigned block=0;block<4 && !error;++block) {
        int n=uart_read_bytes(port_,bytes,sizeof(bytes),0);
        if(n<0) { protocol_.fault(t,NextionProtocol::UartRead); break; }
        if(!n)break;
        for(int i=0;i<n;++i)protocol_.receive(bytes[i],t);
    }
    protocol_.tick(t); inspectFault();
    // Estado seguro inicial antes de anunciar disponibilidad a la aplicacion.
    if(!announced_ && !txPending_ && protocol_.connected()) {
        announced_=true; readyPending_=true;
        ESP_LOGI("Nextion","Session synchronized; application permissions required");
    }
    if(!txPending_ && uart_wait_tx_done(port_,0)==ESP_OK &&
       protocol_.nextCommand(transmitted_,sizeof(transmitted_),t)) {
        uint8_t output[sizeof(transmitted_)+3]; size_t n=strlen(transmitted_);
        memcpy(output,transmitted_,n); memset(output+n,255,3);
        if(uart_write_bytes(port_,output,n+3)!=int(n+3)) {
            protocol_.fault(t,NextionProtocol::UartWrite); inspectFault();
        } else txPending_=true;
    }
    // El usuario puede consultar diagnostico sin llenar permanentemente la cola de trazas.
    NextionProtocol::Trace trace;
    while(protocol_.readTrace(trace)) {}
}

Nextion::Event Nextion::convert(const NextionEvent& e)
{
    Event result; result.type=EventType(e.type); result.sequence=e.sequence;
    result.argument=e.argument; result.evidenceMs=e.evidenceMs;
    result.x=e.x; result.y=e.y; result.session=e.session; result.receivedMs=e.receivedMs;
    return result;
}
NextionEvent Nextion::convert(const Event& e)
{
    NextionEvent result={}; result.type=NextionEventType(e.type); result.sequence=e.sequence;
    result.argument=e.argument; result.evidenceMs=e.evidenceMs;
    result.x=e.x; result.y=e.y; result.session=e.session; result.receivedMs=e.receivedMs;
    return result;
}
bool Nextion::allowed(const Event& e) const
{
    if(!connected())return false;
    if(e.type==MODE_REQUEST)
        return ((e.argument==2 && (status_.uiMask & AUTOMATIC_MODE)) || ((e.argument==4 || e.argument==5) && page()==MODES)) && status_.allowMode && !status_.busy;
    if(e.type==FREE_MODE_REQUEST)
        return e.argument==3 && status_.allowMode && !status_.busy;
    if (e.type == MANUAL_NAV) {
        if (!manualContext()) return false;
        if (page() == FREE) return status_.mode == 3 && (e.argument == VISC || e.argument == ARDUINO);
        return e.argument == FREE;
    }
    if (e.type == ARDUINO_ACTION) return page() == ARDUINO && manualContext();
    if (motorRequest(e.type))
        return page() == VISC && manualContext() && status_.mode == 3 && status_.state == NX_IDLE && !status_.busy;
    if(e.type==FREE_ACTION || e.type==FREE_JOYSTICK) {
        if(!manualContext() || status_.mode!=3 || status_.state!=NX_IDLE || status_.busy)return false;
        if(e.type==FREE_JOYSTICK)return page()==FREE && freeJoystick_;
        if (page() == ARDUINO && e.argument != 1 && e.argument != 2 && e.argument != 6 && e.argument != 7)
            return false;
        if (page() != FREE && page() != ARDUINO) return false;
        return e.argument>=1 && e.argument<=7 && (freeMask_&(1U<<(e.argument-1)));
    }
    if (e.type == AUTO_REQUEST) {
        if (page() != AUTO || status_.mode != 2 || !status_.allowAuto) return false;
        if (e.argument == 1 || e.argument == 2)
            return (status_.uiMask & (e.argument == 1 ? AUTO_LEFT : AUTO_RIGHT)) != 0;
        if (e.argument == 3) return !status_.busy;
        return e.argument >= 4 && e.argument <= 7;
    }
    return true;
}

bool Nextion::read(Event& e)
{
    e={}; if(!initialized_)return false;
    protocol_.tick(now()); inspectFault();
    if(lostPending_) { lostPending_=false; e.type=LINK_LOST; e.session=session_; return true; }
    if(releasePending_) { releasePending_=false; e.type=RELEASE; e.session=session_; return true; }
    NextionEvent raw;
    // Prioridades de STOP/RELEASE y descarte de eventos caducados estan en el nucleo.
    while(protocol_.read(raw,now())) {
        session_=raw.session;
        if(raw.type==NX_LINK_LOST)continue; // Ya reportado por inspectFault.
        if(raw.type==NX_SYNC_REQUIRED)continue; // Snapshot seguro ya preparado.
        if(raw.type==NX_JOYSTICK_RELEASE || raw.type==NX_JOYSTICK_TIMEOUT || raw.type==NX_FREE_RELEASE) {
            e=convert(raw);
            if(raw.type!=NX_FREE_RELEASE)e.type=RELEASE;
            return true;
        }
        e=convert(raw);
        if (e.type == CONTEXT_STOP && e.argument != page()) {
            protocol_.ack(raw, NX_INVALID_ARGUMENT, now());
            continue;
        }
        if (stopRequest(e.type)) {
            status_.allowJoy=false; syncView();
            return true;
        }
        if (!allowed(e)) {
            const bool freeArduinoAction = e.type == FREE_ACTION && manualContext() && status_.mode == 3 &&
                (page() == FREE || page() == ARDUINO) &&
                (e.argument == 1 || e.argument == 2 || e.argument == 6 || e.argument == 7);
            protocol_.ack(raw, freeArduinoAction
                ? NX_ROTATING_UNAVAILABLE : NX_INVALID_ARGUMENT, now());
            continue;
        }
        return true;
    }
    if(readyPending_ && connected()) {
        readyPending_=false; e.type=LINK_READY; e.session=session_; return true;
    }
    e={}; return false;
}

bool Nextion::setStatus(const Status& s)
{
    if(s.mode==1 || s.mode>5 || s.runState>7 || s.side>2)return false;
    if(!connected() && (s.allowMode || s.allowJoy || s.allowMan || s.allowAuto || s.allowAux))return false;
    NextionCentralStatus value;
    value.mode=s.mode; value.state=NextionState(s.runState); value.side=s.side; value.busy=s.busy;
    value.allowMode=s.allowMode; value.allowJoy=s.allowJoy; value.allowManual=s.allowMan;
    value.allowAuto=s.allowAuto; value.allowAux=s.allowAux; value.uiMask=s.uiMask;
    bool changed=value.mode!=status_.mode || value.state!=status_.state || value.side!=status_.side ||
        value.busy!=status_.busy || value.allowMode!=status_.allowMode || value.allowJoy!=status_.allowJoy ||
        value.allowManual!=status_.allowManual || value.allowAuto!=status_.allowAuto || value.allowAux!=status_.allowAux || value.uiMask!=status_.uiMask;
    if(!changed)return true;
    status_=value; return protocol_.setCentralStatus(status_);
}

bool Nextion::setFreeStatus(bool bluetooth, FreeState state, const char* text,
                            uint8_t mask, bool joystick)
{
    char safe[80];
    sanitize(safe, sizeof(safe), text);
    if (!protocol_.setFreeStatus(bluetooth, state, safe, mask, joystick)) return false;
    freeMask_ = state == FREE_READY ? (mask & (bluetooth ? 0x7f : 0x63)) : 0;
    freeJoystick_ = state == FREE_READY && joystick;
    return true;
}

void Nextion::setAutomaticView(const char* text, bool interlock, const char slots[4], int selected)
{
    char safe[64];
    sanitize(safe, sizeof(safe), text);
    protocol_.setAutomaticView(safe, interlock, slots, selected);
}

void Nextion::sanitize(char* out,size_t cap,const char* text)
{
    if(!cap)return;
    size_t n=0;
    if(text)while(*text && n+1<cap) {
        unsigned char c=static_cast<unsigned char>(*text++);
        out[n++]=(c>=32 && c<=126 && c!='"' && c!='\\')?char(c):'?';
    }
    out[n]=0;
}
bool Nextion::scaled(float value,bool signedValue,int32_t& result)
{
    if(std::isnan(value)) { result=signedValue?-9999:-1; return true; }
    if(!std::isfinite(value) || (!signedValue && value<0))return false;
    double rounded=std::round(double(value)*10.0);
    if(rounded>2147483647.0 || rounded<-2147483647.0 || (signedValue && rounded==-9999))return false;
    result=int32_t(rounded); return true;
}
bool Nextion::publishTelemetry() { return protocol_.setTelemetry(telemetry_); }
void Nextion::setClassification(uint8_t section1, uint8_t section2, uint8_t section3)
{
    protocol_.setClassification(section1, section2, section3);
}
bool Nextion::setTelemetry(const Telemetry& input)
{
    NextionTelemetry value;
    if(!scaled(input.viscosity,false,value.viscosity) || !scaled(input.rpm,false,value.rpm) ||
       !scaled(input.temperature,true,value.temperature))return false;
    for (unsigned i=0;i<3;++i) {
        if (std::isfinite(input.motorRpm[i])) {
            int n=snprintf(value.speeds[i],sizeof(value.speeds[i]),"%.1f",input.motorRpm[i]);
            if (n<0 || unsigned(n)>=sizeof(value.speeds[i])) strcpy(value.speeds[i],"--");
        } else strcpy(value.speeds[i],"--");
    }
    sanitize(value.measured,sizeof(value.measured),input.measured);
    value.spindle=input.spindle; value.archived=input.archived;
    value.source=input.source; value.valid=input.valid; value.remoteValid=input.remoteValid;
    value.sample=input.sample?input.sample:telemetry_.sample;
    sanitize(value.remote,sizeof(value.remote),input.remote);
    // Un mismo ID puede cambiar validez, pero no renueva dataRev.
    bool sameData=value.viscosity==telemetry_.viscosity && value.rpm==telemetry_.rpm &&
        value.temperature==telemetry_.temperature &&
        value.source==telemetry_.source && value.valid==telemetry_.valid && value.remoteValid==telemetry_.remoteValid &&
        !strcmp(value.remote,telemetry_.remote);
    if(sameData && value.archived==telemetry_.archived && !memcmp(value.speeds,telemetry_.speeds,sizeof(value.speeds)) &&
       value.spindle==telemetry_.spindle && !strcmp(value.measured,telemetry_.measured)) {
        if (value.sample!=telemetry_.sample) {
            telemetry_.sample=value.sample;
            protocol_.refreshSample(value.sample);
        }
        return true;
    }
    telemetry_=value; return publishTelemetry();
}
bool Nextion::setViscosity(float value)
{
    int32_t n; if(!scaled(value,false,n))return false;
    if(n==telemetry_.viscosity)return true;
    telemetry_.viscosity=n; return publishTelemetry();
}
bool Nextion::setRPM(float value)
{
    int32_t n; if(!scaled(value,false,n))return false;
    if(n==telemetry_.rpm)return true;
    telemetry_.rpm=n; return publishTelemetry();
}
bool Nextion::setTemperature(float value)
{
    int32_t n; if(!scaled(value,true,n))return false;
    if(n==telemetry_.temperature)return true;
    telemetry_.temperature=n; return publishTelemetry();
}
bool Nextion::setSource(bool source,bool valid)
{
    if(telemetry_.source==source && telemetry_.valid==valid)return true;
    telemetry_.source=source; telemetry_.valid=valid; return publishTelemetry();
}
bool Nextion::setRemoteStatus(const char* text,bool valid)
{
    char out[27]; sanitize(out,sizeof(out),text);
    if(telemetry_.remoteValid==valid && !strcmp(out,telemetry_.remote))return true;
    strcpy(telemetry_.remote,out); telemetry_.remoteValid=valid; return publishTelemetry();
}
bool Nextion::commitTelemetry(uint32_t sample)
{
    if(!sample)return false;
    if(sample==telemetry_.sample)return true;
    telemetry_.sample=sample; return publishTelemetry();
}
bool Nextion::addViscositySample(float value, uint32_t receivedAt, bool retained)
{
    int32_t n; return scaled(value,false,n) && n>=0 && protocol_.addPoint(n,receivedAt,retained);
}
bool Nextion::clearGraph(int lowCp,int highCp) { return protocol_.clearGraph(lowCp,highCp); }
bool Nextion::ack(const Event& e,uint8_t result)
{
    if(!connected() || result>PROTOCOL_ERROR)return false;
    return protocol_.ack(convert(e),NextionResult(result),now());
}
bool Nextion::complete(const Event& e,uint8_t result)
{
    if(!connected() || result>PROTOCOL_ERROR)return false;
    return protocol_.complete(convert(e),NextionResult(result));
}
