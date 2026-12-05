#pragma once

#include "ChannelProtocolV2.h"

namespace channel {
constexpr int64_t statusInterval = 500000;
constexpr int64_t leaseDuration = 2000000;

class Session {
public:
    explicit Session(Role role) : role(role) {}
    void start(uint64_t bootNonce, uint32_t centralSession);
    void observe(const Message& message, int64_t received, int64_t now, uint8_t actual,
                 uint32_t challenge);
    bool outbound(Message& message, int64_t now, uint8_t actual, bool localPermission,
                  bool cameraIdle, bool automaticPermission = false, bool protectedScan = false);
    bool synchronized(int64_t now) const;
    bool authorized(int64_t now, bool automatic = false) const;
    bool permissionSeen(bool automatic) const { return (automatic ? automaticGrant : grant) >= 0; }
    bool accept(const Message& message, int64_t received, int64_t now, uint8_t actual);
    bool stamp(Message& message, int64_t now, uint8_t actual);
    bool fencePending() const { return exitFence != 0; }
    uint64_t localBoot() const { return local; }
    uint64_t peerBoot() const { return remote; }
    uint32_t generation() const { return epoch; }
    void invalidate();
    void retryHeartbeat(int64_t now);
    void fence(uint32_t id);
    void clearFence();
    int64_t quiescentAfter(int64_t now) const;

private:
    const Role role;
    uint64_t local{}, remote{}, candidate{};
    uint32_t epoch{}, candidateEpoch{}, probe{}, proof{}, sent{}, accepted{}, exitFence{}, observedFence{};
    int64_t lastRx{-1}, lastTx{-1}, grant{-1}, automaticGrant{-1}, quiet{-1};
    int64_t heartbeatRetryAt{-1};
    uint16_t lastDetail{UINT16_MAX};
    bool challengePending{};
};
}
