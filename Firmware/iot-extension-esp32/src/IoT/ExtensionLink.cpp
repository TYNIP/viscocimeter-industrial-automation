#include "ExtensionLink.h"
#include "ExtensionSignals.h"

#include <algorithm>
#include <charconv>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include "SimpleMessage.h"
#include "../config/settings.h"

namespace extension {
namespace {
constexpr char signalSchema[] = "4";
constexpr const char* types[] = {"HELLO", "OFFER", "BEAT", "STATUS", "CMD", "ACK", "ERR", "INPUT", "OUTPUT", "EVENT"};

bool reportKind(Kind kind)
{
    return kind == Kind::Input || kind == Kind::Output || kind == Kind::InputEvent;
}
bool permitsCause(Kind kind, const char* name, bool high)
{
    if (kind == Kind::Output) return !high && name && !std::strcmp(name, "PUMP");
    return (kind == Kind::Input || kind == Kind::InputEvent) && name && !std::strcmp(name, "NEMA_NEXT");
}
const char* errorName(ResultCode code)
{
    if (code == ResultCode::Unconfigured) return "UNCONFIGURED";
    if (code == ResultCode::Denied) return "DENIED";
    if (code == ResultCode::GpioError) return "GPIO_ERROR";
    return "UNSUPPORTED";
}
bool emergencyReport(Kind kind, const char* name)
{
    return kind == Kind::InputEvent && !std::strcmp(name, "EMERGENCY_STOP");
}

bool requestOn(const char* name)
{
    return name && (!std::strcmp(name, "LEFT_REQUEST_ON") || !std::strcmp(name, "RIGHT_REQUEST_ON"));
}

bool requestOff(const char* name)
{
    return name && (!std::strcmp(name, "LEFT_REQUEST_OFF") || !std::strcmp(name, "RIGHT_REQUEST_OFF"));
}

bool stationEvent(const Frame& frame)
{
    return frame.kind == Kind::InputEvent && std::strcmp(frame.name, "NEMA_NEXT") == 0;
}

bool named(const char* name)
{
    if (!name) return false;
    const size_t size = strnlen(name, nameSize);
    if (!size || size == nameSize) return false;
    for (size_t i = 0; i < size; ++i) {
        const char c = name[i];
        if (!(c >= 'A' && c <= 'Z') && !(c >= '0' && c <= '9') && c != '_') return false;
    }
    return true;
}

template<typename Number>
bool number(const char* text, Number& value, int base = 10)
{
    if (!text || !*text) return false;
    const auto end = text + std::strlen(text);
    if (base == 16 && end - text != 16) return false;
    const auto parsed = std::from_chars(text, end, value, base);
    return parsed.ec == std::errc{} && parsed.ptr == end && value != 0;
}

bool equal(const char* value, const char* expected)
{
    return value && !std::strcmp(value, expected);
}

bool reportName(Kind kind, const char* name, bool value)
{
    Classification category;
    if (kind == Kind::Output)
        return equal(name, "STOPPED") || (value && parseClassification(name, category)) ||
               std::any_of(outputNames, outputNames + outputCount, [name](const char* s) { return equal(name, s); });
    return std::any_of(inputNames, inputNames + inputCount, [name](const char* s) { return equal(name, s); });
}
}

bool unicast(const uint8_t (&mac)[6])
{
    constexpr uint8_t zero[6]{};
    return !(mac[0] & 1) && std::memcmp(mac, zero, sizeof(zero));
}

bool accepts(const uint8_t* source, const uint8_t* destination,
             const uint8_t (&peer)[6], const uint8_t (&self)[6])
{
    return source && destination && !std::memcmp(source, peer, sizeof(peer)) &&
           !std::memcmp(destination, self, sizeof(self));
}

size_t encode(char (&wire)[payloadLimit], const Frame& frame)
{
    const auto type = static_cast<unsigned>(frame.kind);
    if (type >= sizeof(types) / sizeof(types[0]) || !frame.central) return 0;
    char nonce[17];
    SimpleMessage message;
    message.add("TYPE", types[type]);
    std::snprintf(nonce, sizeof(nonce), "%016" PRIx64, frame.central);
    message.add("C", nonce);

    if (frame.kind != Kind::Hello) {
        if (!frame.extension) return 0;
        std::snprintf(nonce, sizeof(nonce), "%016" PRIx64, frame.extension);
        message.add("E", nonce);
        if (frame.kind != Kind::Offer) {
            if (!frame.id) return 0;
            message.add("ID", static_cast<unsigned>(frame.id));
        }
    }
    switch (frame.kind) {
    case Kind::Hello: case Kind::Offer: message.add("IO", signalSchema); break;
    case Kind::Status: message.add("STATE", "READY"); break;
    case Kind::Beat:
        if (frame.press || frame.proof) {
            if (!frame.press || !frame.proof) return 0;
            message.add("PRESS", unsigned(frame.press));
            message.add("REF", unsigned(frame.proof));
        }
        break;
    case Kind::Command:
        if (!named(frame.name)) return 0;
        message.add("CMD", frame.name);
        if (startsFeed(autoCommand(frame.name))) {
            if (!frame.maxHoldMs) return 0;
            message.add("MS", unsigned(frame.maxHoldMs));
        }
        if (requestOn(frame.name)) {
            if (!frame.proof) return 0;
            message.add("REF", unsigned(frame.proof));
        }
        break;
    case Kind::Ack: message.add("RESULT", "OK"); break;
    case Kind::Error: message.add("RESULT", errorName(frame.code)); break;
    case Kind::Input: case Kind::Output: case Kind::InputEvent:
        if (!named(frame.name) || !reportName(frame.kind, frame.name, frame.value)) return 0;
        message.add("NAME", frame.name);
        message.add("VALUE", frame.value ? "1" : "0");
        if (frame.proof) {
            if (!permitsCause(frame.kind, frame.name, frame.value)) return 0;
            message.add("REF", unsigned(frame.proof));
        }
        break;
    default: break;
    }
    if (!message.valid() || message.size() > sizeof(wire)) return 0;
    std::memcpy(wire, message.text(), message.size());
    return message.size();
}

bool decode(Frame& frame, const char* wire, size_t size)
{
    if (!wire || !size || size > payloadLimit || std::memchr(wire, 0, size)) return false;
    char text[payloadLimit + 1];
    std::memcpy(text, wire, size);
    text[size] = 0;
    SimpleMessage message;
    Frame parsed{};
    if (!message.parse(text) || !number(message.get("C"), parsed.central, 16)) return false;
    const char* type = message.get("TYPE");
    unsigned index = 0;
    for (const char* name : types) {
        if (equal(type, name)) break;
        ++index;
    }
    if (index == sizeof(types) / sizeof(types[0])) return false;
    parsed.kind = static_cast<Kind>(index);
    unsigned fields = 2;
    if (parsed.kind != Kind::Hello) {
        if (!number(message.get("E"), parsed.extension, 16)) return false;
        ++fields;
        if (parsed.kind != Kind::Offer) {
            if (!number(message.get("ID"), parsed.id)) return false;
            ++fields;
        }
    }
    const char* name = nullptr;
    switch (parsed.kind) {
    case Kind::Hello: case Kind::Offer:
        if (!equal(message.get("IO"), signalSchema)) return false;
        ++fields;
        break;
    case Kind::Status:
        if (!equal(message.get("STATE"), "READY")) return false;
        ++fields;
        break;
    case Kind::Beat:
        if (message.has("PRESS") || message.has("REF")) {
            if (!number(message.get("PRESS"), parsed.press) || !number(message.get("REF"), parsed.proof)) return false;
            fields += 2;
        }
        break;
    case Kind::Command:
        name = message.get("CMD");
        ++fields;
        if (startsFeed(autoCommand(name))) {
            if (!number(message.get("MS"), parsed.maxHoldMs)) return false;
            ++fields;
        }
        if (requestOn(name)) {
            if (!number(message.get("REF"), parsed.proof)) return false;
            ++fields;
        }
        break;
    case Kind::Ack:
        if (!equal(message.get("RESULT"), "OK")) return false;
        ++fields;
        break;
    case Kind::Error: {
        const char* result = message.get("RESULT");
        if (equal(result, "UNCONFIGURED")) parsed.code = ResultCode::Unconfigured;
        else if (equal(result, "DENIED")) parsed.code = ResultCode::Denied;
        else if (equal(result, "GPIO_ERROR")) parsed.code = ResultCode::GpioError;
        else if (!equal(result, "UNSUPPORTED")) return false;
        ++fields;
        break;
    }
    case Kind::Input: case Kind::Output: case Kind::InputEvent:
        name = message.get("NAME");
        if (!equal(message.get("VALUE"), "0") && !equal(message.get("VALUE"), "1")) return false;
        parsed.value = equal(message.get("VALUE"), "1");
        if (message.has("REF")) {
            if (!permitsCause(parsed.kind, name, parsed.value) ||
                !number(message.get("REF"), parsed.proof)) return false;
            ++fields;
        }
        fields += 2;
        break;
    default: break;
    }
    if (parsed.kind == Kind::Command || reportKind(parsed.kind)) {
        if (!named(name) || (reportKind(parsed.kind) && !reportName(parsed.kind, name, parsed.value))) return false;
        std::strcpy(parsed.name, name);
    }
    if (static_cast<unsigned>(std::count(text, text + size, ';')) + 1 != fields) return false;
    frame = parsed;
    return true;
}

uint8_t nextChannel(uint16_t allowed, uint8_t current)
{
    for (unsigned step = 1; step <= 14; ++step) {
        const auto candidate = 1 + (unsigned(current) + step - 1) % 14;
        if (allowed & (1u << candidate)) return uint8_t(candidate);
    }
    return 0;
}

uint64_t Link::nonce() const
{
    const auto value = random_();
    return value ? value : 1;
}

void Link::finish(ResultCode code)
{
    if (code != ResultCode::Ok && pressId_ == outgoing_.id) endRequest();
    result_ = {outgoing_.id, code};
    outgoing_.id = 0; // Retain the completed name until the result is consumed (STOP priority).
}

void Link::rememberStatus(uint32_t id, int64_t now)
{
    proof_[1] = proof_[0];
    proof_[0] = {id, now};
}

int64_t Link::requestDeadline(uint32_t proof, int64_t now) const
{
    for (const auto& status : proof_) {
        if (proof && status.id == proof && now >= status.at && now - status.at < IOT_REQUEST_PROOF_US)
            return std::min(now + IOT_REQUEST_LEASE_US, status.at + IOT_REQUEST_PROOF_US);
    }
    return 0;
}

void Link::endRequest()
{
    pressId_ = touchProof_ = 0;
    evidenceAt_ = firstEvidenceAt_ = leaseUntil_ = 0;
    touchPending_ = false;
}

void Link::reset(int64_t now)
{
    ++generation_;
    revokeStation();
    endRequest();
    proof_[0] = proof_[1] = {};
    if (outgoing_.id) finish(ResultCode::LinkLost);
    central_ = role_ == Role::Central ? nonce() : 0;
    extension_ = offeredCentral_ = offeredExtension_ = 0;
    sequence_ = lastHealth_ = lastInput_ = lastStation_ = stationReceipt_ = 0;
    lastHealthAt_ = nextHealth_ = nextSend_ = now;
    online_ = offerPending_ = replyPending_ = false;
    lastCommand_ = latestInput_ = {};
}

void Link::expire(int64_t now)
{
    if (role_ == Role::Extension && now >= stationExpires_) finishStation(StationProgress::Expired);
    if ((extension_ && now - lastHealthAt_ >= IOT_LINK_TIMEOUT_US) || sequence_ == UINT32_MAX) reset(now);
    if (role_ == Role::Extension && leaseUntil_ && now >= leaseUntil_) revokeRequest();
    if (outgoing_.id && now - commandAt_ >= IOT_COMMAND_TIMEOUT_US) {
        const bool stopping = equal(outgoing_.name, "STOP");
        finish(ResultCode::Timeout);
        if (stopping) reset(now);
    }
}

Event Link::receive(const char* wire, size_t size, int64_t now, uint32_t* pingId)
{
    expire(now);
    Frame frame{};
    if (!decode(frame, wire, size)) return Event::Malformed;

    if (role_ == Role::Extension && frame.kind == Kind::Hello) {
        if (offeredCentral_ != frame.central) {
            offeredCentral_ = frame.central;
            offeredExtension_ = frame.central == central_ ? extension_ : nonce();
        }
        offerPending_ = true;
        return Event::Hello;
    }

    if (role_ == Role::Central && frame.kind == Kind::Offer && frame.central == central_ && !extension_) {
        extension_ = frame.extension;
        lastHealthAt_ = nextHealth_ = now;
        return Event::Offer;
    }

    if (role_ == Role::Extension && frame.kind == Kind::Beat &&
        (frame.central != central_ || frame.extension != extension_) &&
        frame.central == offeredCentral_ && frame.extension == offeredExtension_) {
        // Only proof of the fresh challenge replaces a live session.
        ++generation_;
        revokeStation();
        endRequest();
        proof_[0] = proof_[1] = {};
        central_ = frame.central;
        extension_ = frame.extension;
        sequence_ = lastHealth_ = 0;
        replyPending_ = offerPending_ = false;
        lastCommand_ = latestInput_ = {};
        nextHealth_ = now;
    }

    if (frame.central != central_ || frame.extension != extension_ || !extension_) return Event::Ignored;
    if (frame.kind == (role_ == Role::Central ? Kind::Status : Kind::Beat)) {
        if (frame.id > lastHealth_) {
            lastHealth_ = frame.id;
            lastHealthAt_ = now;
            online_ = true;
            if (role_ == Role::Central) rememberStatus(frame.id, now);
            else if (frame.press && frame.press == pressId_) {
                const auto until = requestDeadline(frame.proof, now);
                if (until > leaseUntil_ && request_ && request_(left_, true, until) == ResultCode::Ok)
                    leaseUntil_ = until;
            }
        }
        return Event::Ignored;
    }
    if (!online_) return Event::Ignored;

    if (role_ == Role::Central) {
        if ((frame.kind == Kind::Ack || frame.kind == Kind::Error) && frame.id == outgoing_.id && attempts_) {
            const bool failedStop = frame.kind == Kind::Error && equal(outgoing_.name, "STOP");
            finish(frame.kind == Kind::Ack ? ResultCode::Ok : frame.code);
            if (failedStop) reset(now); // Force a fresh safe session if STOP could not be applied.
        }
        if (reportKind(frame.kind) && frame.id > lastInput_) {
            lastInput_ = frame.id;
            latestInput_ = frame;
            if (stationEvent(frame)) lastStation_ = frame.id;
        }
        // The peer can retry after a lost receipt without redispatching the edge.
        if (stationEvent(frame) && frame.id == lastStation_ && frame.id == lastInput_)
            stationReceipt_ = frame.id;
        return Event::Ignored;
    }

    if (frame.kind == Kind::Ack && stationAttempts_ && stationEvent(latestInput_) && frame.id == latestInput_.id) {
        finishStation(StationProgress::Acknowledged);
        return Event::Ignored;
    }
    if (frame.kind != Kind::Command || frame.id < lastCommand_.id) return Event::Ignored;
    if (frame.id == lastCommand_.id) {
        if (equal(frame.name, lastCommand_.name)) replyPending_ = true;
        return Event::Ignored;
    }
    const bool fencing = equal(frame.name, "STOP") || equal(frame.name, "CLEAR_STOP");
    Classification category;
    if (fencing) revokeStation();
    if (latestInput_.kind == Kind::Output && parseClassification(latestInput_.name, category) &&
        (fencing || parseClassification(frame.name, category))) latestInput_ = {};
    // The old HIGH report may still be queued behind the OFF ACK.
    if (latestInput_.kind == Kind::Output && latestInput_.value &&
        ((equal(latestInput_.name, "LEFT_REQUEST") && (fencing || equal(frame.name, "LEFT_REQUEST_OFF"))) ||
         (equal(latestInput_.name, "RIGHT_REQUEST") && (fencing || equal(frame.name, "RIGHT_REQUEST_OFF")))))
        latestInput_ = {};
    if (fencing || (requestOff(frame.name) && left_ == (frame.name[0] == 'L'))) endRequest();
    lastCommand_ = frame;
    replyPending_ = true;
    const auto automatic = autoCommand(frame.name);
    if (automatic != AutoCommand::Count) {
        lastReply_ = automatic_ ? automatic_(automatic, frame.id, frame.maxHoldMs) : ResultCode::Unsupported;
        return Event::Ignored;
    }
    if (requestOn(frame.name)) {
        const bool left = frame.name[0] == 'L';
        const auto until = requestDeadline(frame.proof, now);
        lastReply_ = !pressId_ && until && request_ ? request_(left, false, until) : ResultCode::Denied;
        if (lastReply_ == ResultCode::Ok) {
            pressId_ = frame.id;
            left_ = left;
            leaseUntil_ = until;
        }
        return Event::Ignored;
    }
    const bool ping = equal(frame.name, "PING");
    lastReply_ = ping ? ResultCode::Ok : apply_ ? apply_(frame.name) : ResultCode::Unsupported;
    if (lastReply_ == ResultCode::Ok && equal(frame.name, "CLEAR_STOP") && latestInput_.kind == Kind::InputEvent &&
        (equal(latestInput_.name, "EMERGENCY_STOP") || equal(latestInput_.name, "EMERGENCY_RESUME"))) latestInput_ = {};
    if (!ping) return Event::Ignored;
    if (pingId) *pingId = frame.id;
    return Event::Ping;
}

void Link::revokeRequest()
{
    if ((pressId_ && lastCommand_.id == pressId_) || autoCommand(lastCommand_.name) != AutoCommand::Count)
        lastReply_ = ResultCode::Denied;
    if (latestInput_.proof) {
        revokeStation();
        latestInput_ = {};
    }
    if (latestInput_.kind == Kind::Output && latestInput_.value &&
        (equal(latestInput_.name, "LEFT_REQUEST") || equal(latestInput_.name, "RIGHT_REQUEST"))) latestInput_ = {};
    endRequest();
}

void Link::revokeClassification()
{
    Classification category;
    if (lastReply_ == ResultCode::Ok && (parseClassification(lastCommand_.name, category) || equal(lastCommand_.name, "CLEAR_STOP")))
        lastReply_ = ResultCode::Denied; // Keep the ID fenced without replaying success after local emergency.
    if (latestInput_.kind == Kind::Output && parseClassification(latestInput_.name, category) &&
        category >= Classification::High && category <= Classification::Waste) latestInput_ = {};
}

void Link::finishStation(StationProgress progress)
{
    if (role_ != Role::Extension || !stationEvent(latestInput_)) return;
    if (!stationAttempts_) latestInput_.id = 0;
    if (stationTrace_) stationTrace_(latestInput_, progress);
    latestInput_ = {};
    stationAttempts_ = 0;
    stationExpires_ = 0;
}

void Link::revokeStation()
{
    finishStation(StationProgress::Fenced);
}

bool Link::transmit(const Frame& frame, int64_t now, Send send)
{
    nextSend_ = now + IOT_TX_GAP_US;
    return send(frame);
}

void Link::update(int64_t now, Send send)
{
    expire(now);
    if (!send || now < nextSend_) return;

    if (role_ == Role::Extension) {
        if (online_ && latestInput_.id && emergencyReport(latestInput_.kind, latestInput_.name)) {
            latestInput_.id = sequence_ + 1;
            if (transmit(latestInput_, now, send)) {
                ++sequence_;
                latestInput_ = {};
            }
            return;
        }
        if (offerPending_) {
            if (transmit({Kind::Offer, offeredCentral_, offeredExtension_}, now, send)) offerPending_ = false;
            return;
        }
        if (replyPending_) {
            Frame reply{lastReply_ == ResultCode::Ok ? Kind::Ack : Kind::Error, central_, extension_, lastCommand_.id};
            reply.code = lastReply_;
            if (transmit(reply, now, send)) replyPending_ = false;
            return;
        }
        if (!online_) return;
    } else if (outgoing_.id && attempts_ < IOT_COMMAND_ATTEMPTS && now >= nextCommand_ &&
               (!requestOn(outgoing_.name) || (outgoing_.proof && now >= firstEvidenceAt_ &&
                now - firstEvidenceAt_ < IOT_REQUEST_EVIDENCE_US))) {
        if (transmit(outgoing_, now, send)) {
            ++attempts_;
            nextCommand_ = now + (requestOn(outgoing_.name) ? IOT_TX_GAP_US * 2 : IOT_COMMAND_RETRY_US);
        }
        return;
    }

    // Never maintain the remote actuator lease while STOP is unconfirmed.
    if (outgoing_.id && equal(outgoing_.name, "STOP")) return;
    const bool held = role_ == Role::Central && touchPending_ && now >= evidenceAt_ &&
                      now - evidenceAt_ < IOT_REQUEST_EVIDENCE_US;
    if (!held && now < nextHealth_) {
        if (role_ == Role::Central && stationReceipt_) {
            // ACK here confirms application receipt. Station authority stays in Central.
            if (transmit({Kind::Ack, central_, extension_, stationReceipt_}, now, send)) stationReceipt_ = 0;
        } else if (role_ == Role::Extension && latestInput_.id) {
            const bool station = stationEvent(latestInput_);
            const bool first = !station || !stationAttempts_;
            if (first) latestInput_.id = sequence_ + 1;
            if (transmit(latestInput_, now, send)) {
                if (first) ++sequence_;
                if (!station) latestInput_ = {};
                else if (++stationAttempts_ <= 2 && stationTrace_)
                    stationTrace_(latestInput_, first ? StationProgress::Sent : StationProgress::Retried);
            }
        }
        return;
    }
    const Kind kind = role_ == Role::Extension ? Kind::Status : extension_ ? Kind::Beat : Kind::Hello;
    Frame health{kind, central_, extension_, sequence_ + 1};
    if (held && kind == Kind::Beat) {
        health.press = pressId_;
        health.proof = touchProof_;
    }
    if (transmit(health, now, send)) {
        if (kind == Kind::Status) rememberStatus(health.id, now);
        if (held) touchPending_ = false;
        nextHealth_ = now + IOT_HEALTH_PERIOD_US;
        ++sequence_;
    }
}

uint32_t Link::command(const char* name, int64_t now, uint32_t maxHoldMs)
{
    expire(now);
    if (role_ != Role::Central || !online_ || !named(name)) return 0;
    if (requestOn(name) && pressId_) return 0;
    if (startsFeed(autoCommand(name)) != (maxHoldMs != 0)) return 0;
    if (equal(name, "STOP")) {
        endRequest();
        if (outgoing_.id && equal(outgoing_.name, "STOP")) return outgoing_.id;
        result_ = {};
        nextSend_ = now;
    } else if (requestOff(name)) {
        if ((outgoing_.id || result_.id) && equal(outgoing_.name, "STOP")) return 0;
        if (outgoing_.id && equal(outgoing_.name, name)) return outgoing_.id;
        if (outgoing_.id && requestOff(outgoing_.name)) return 0;
        if (left_ == (name[0] == 'L')) endRequest();
        result_ = {};
        nextSend_ = now;
    } else if (outgoing_.id || result_.id) {
        return 0;
    }
    outgoing_ = {Kind::Command, central_, extension_, ++sequence_};
    outgoing_.maxHoldMs = maxHoldMs;
    std::strcpy(outgoing_.name, name);
    if (requestOn(name)) {
        pressId_ = outgoing_.id;
        left_ = name[0] == 'L';
    }
    attempts_ = 0;
    commandAt_ = nextCommand_ = now;
    return outgoing_.id;
}

bool Link::refreshRequest(uint32_t pressId, int64_t evidenceAt)
{
    if (role_ != Role::Central || !online_ || !pressId || pressId != pressId_ ||
        evidenceAt <= evidenceAt_ || (!evidenceAt_ && evidenceAt - commandAt_ >= IOT_REQUEST_EVIDENCE_US) ||
        (evidenceAt_ && evidenceAt - evidenceAt_ >= IOT_REQUEST_EVIDENCE_US))
        return false;
    for (const auto& status : proof_) {
        if (!status.id || status.at > evidenceAt || evidenceAt - status.at >= IOT_REQUEST_PROOF_US) continue;
        // A touch can echo only an IoT STATUS Central had already received at touch time.
        if (outgoing_.id == pressId && !outgoing_.proof) {
            outgoing_.proof = status.id;
            firstEvidenceAt_ = evidenceAt;
        }
        evidenceAt_ = evidenceAt;
        touchProof_ = status.id;
        touchPending_ = true;
        return true;
    }
    return false;
}

bool Link::result(Result& result)
{
    if (!result_.id) return false;
    result = result_;
    result_ = {};
    return true;
}

bool Link::publish(Kind kind, const char* name, bool value, int64_t expiresAt, uint32_t cause)
{
    if (role_ != Role::Extension || !online_ || !reportKind(kind) || !named(name) || !reportName(kind, name, value) ||
        (latestInput_.id && !emergencyReport(kind, name))) return false;

    if (cause && !permitsCause(kind, name, value)) return false;
    if (kind == Kind::InputEvent && equal(name, "NEMA_NEXT") && (!value || expiresAt <= 0)) return false;
    if (emergencyReport(kind, name)) revokeStation();
    stationExpires_ = expiresAt;
    latestInput_ = {kind, central_, extension_, 1};
    std::strcpy(latestInput_.name, name);
    latestInput_.value = value;
    latestInput_.proof = cause;
    return true;
}

bool Link::input(Frame& frame)
{
    if (role_ != Role::Central || !latestInput_.id) return false;
    frame = latestInput_;
    latestInput_ = {};
    return true;
}
}
