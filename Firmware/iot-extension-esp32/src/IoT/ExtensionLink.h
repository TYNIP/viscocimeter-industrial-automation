#pragma once

#include <cstddef>
#include <cstdint>

namespace extension {

constexpr size_t payloadLimit = 112;
constexpr size_t nameSize = 25;

enum class AutoCommand : uint8_t;
enum class Role : uint8_t { Central, Extension };
enum class Kind : uint8_t { Hello, Offer, Beat, Status, Command, Ack, Error, Input, Output, InputEvent };
enum class Event : uint8_t { Ignored, Malformed, Hello, Offer, Ping };
enum class ResultCode : uint8_t { Ok, Unsupported, Timeout, LinkLost, Denied, GpioError, Unconfigured };
enum class StationProgress : uint8_t { Sent, Retried, Acknowledged, Expired, Fenced };

struct Frame {
    Kind kind{};
    uint64_t central{}, extension{};
    uint32_t id{};
    char name[nameSize]{};
    bool value{};
    ResultCode code{ResultCode::Unsupported};
    uint32_t press{}, proof{}, maxHoldMs{};
};
struct Result {
    uint32_t id{};
    ResultCode code{};
};

bool unicast(const uint8_t (&mac)[6]);
bool accepts(const uint8_t* source, const uint8_t* destination,
             const uint8_t (&peer)[6], const uint8_t (&self)[6]);
size_t encode(char (&wire)[payloadLimit], const Frame& frame);
bool decode(Frame& frame, const char* wire, size_t size);
uint8_t nextChannel(uint16_t allowed, uint8_t current);

class Link {
public:
    using Random = uint64_t (*)();
    using Send = bool (*)(const Frame&);
    using Apply = ResultCode (*)(const char*);

    using Request = ResultCode (*)(bool left, bool renewal, int64_t expiresAt);
    using Automatic = ResultCode (*)(AutoCommand, uint32_t id, uint32_t maxHoldMs);
    using StationTrace = void (*)(const Frame&, StationProgress);
    Link(Role role, Random random, Apply apply = nullptr, Request request = nullptr, Automatic automatic = nullptr,
         StationTrace stationTrace = nullptr)
        : role_(role), random_(random), apply_(apply), request_(request), automatic_(automatic),
          stationTrace_(stationTrace) {}
    void reset(int64_t now);
    Event receive(const char* wire, size_t size, int64_t now, uint32_t* pingId = nullptr);
    void update(int64_t now, Send send);
    void revokeClassification();
    void revokeRequest();
    void revokeStation();
    bool connected() const { return online_; }
    uint32_t generation() const { return generation_; }
    uint32_t command(const char* name, int64_t now, uint32_t maxHoldMs = 0);
    bool refreshRequest(uint32_t pressId, int64_t evidenceAt);
    bool result(Result& result);
    bool publishInput(const char* name, bool value) { return publish(Kind::Input, name, value); }
    bool publish(Kind kind, const char* name, bool value, int64_t expiresAt = 0, uint32_t cause = 0);
    bool reportPending() const { return latestInput_.id != 0; }
    bool input(Frame& frame);

private:
    void expire(int64_t now);
    void rememberStatus(uint32_t id, int64_t now);
    int64_t requestDeadline(uint32_t proof, int64_t now) const;
    void endRequest();
    uint64_t nonce() const;
    bool transmit(const Frame& frame, int64_t now, Send send);
    void finish(ResultCode code);
    void finishStation(StationProgress progress);

    const Role role_;
    const Random random_;
    const Apply apply_;
    const Request request_;
    const Automatic automatic_;
    const StationTrace stationTrace_;
    struct StatusProof { uint32_t id{}; int64_t at{}; };
    StatusProof proof_[2]{};
    uint32_t pressId_{}, touchProof_{};
    int64_t evidenceAt_{}, firstEvidenceAt_{}, leaseUntil_{};
    bool left_{}, touchPending_{};
    uint64_t central_{}, extension_{}, offeredCentral_{}, offeredExtension_{};
    uint32_t generation_{}, sequence_{}, lastHealth_{}, lastInput_{}, lastStation_{}, stationReceipt_{};
    int64_t lastHealthAt_{}, nextHealth_{}, nextSend_{}, commandAt_{}, nextCommand_{};
    bool online_{}, offerPending_{}, replyPending_{};
    unsigned attempts_{}, stationAttempts_{};
    int64_t stationExpires_{};
    ResultCode lastReply_{};
    Frame outgoing_{}, lastCommand_{}, latestInput_{};
    Result result_{};
};
}
