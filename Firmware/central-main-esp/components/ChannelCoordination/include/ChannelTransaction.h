#pragma once

#include "ChannelProtocolV2.h"

namespace channel {
class Transaction {
public:
    explicit Transaction(Role role) : role(role) {}
    bool begin(Operation operation, uint8_t target, uint32_t id, int64_t now, bool automatic = false);
    bool started() const { return phase == Phase::executing; }
    bool executingAllowed(int64_t now) const { return started() && !cancelled && now < deadline; }
    bool active() const { return phase != Phase::idle; }
    bool quiescent() const { return phase == Phase::idle || phase == Phase::complete; }
    bool needsPreparation() const { return phase == Phase::radioPrepare; }
    bool switching() const { return phase == Phase::switching || phase == Phase::arrived; }
    bool requiresRecovery() const { return switching() && cancelled; }
    bool faulted() const { return active() && cancelled; }
    uint8_t destination() const { return target; }
    Operation operationKind() const { return static_cast<Operation>(operation & operationMask); }
    bool automatic() const { return (operation & automaticTransaction) != 0; }
    bool scanGrace(int64_t now) const
    { return phase == Phase::executing && !cancelled && operationKind() == Operation::scan && now < scanUntil; }
    void prepared(bool ok, int64_t now);
    uint8_t requestedChannel(int64_t now) const;
    void retuned(bool ok, int64_t now);
    void recovered();
    void peerRebooted();
    void abandon(int64_t now);
    void finish(bool ok, int64_t now);
    void service(bool permitted, bool synchronized, int64_t now);
    void observe(const Message& message, bool permitted, int64_t now);
    bool outbound(Message& message, int64_t now);
    bool confirming(const Message& message) const;

private:
    enum class Phase { idle, request, prepare, radioPrepare, ready, switching, arrived, executing, complete };
    const Role role;
    Phase phase{Phase::idle};
    uint32_t id{}, lastId{};
    uint16_t operation{}, result{};
    uint8_t target{};
    int64_t deadline{}, nextTx{}, switchAt{}, scanUntil{};
    bool cancelled{};
};
}
