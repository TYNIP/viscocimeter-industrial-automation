#include "ChannelTransaction.h"

namespace channel {
namespace {
constexpr int64_t retry = 250000;
constexpr int64_t prepareTimeout = 3000000;
constexpr int64_t completionTimeout = 5000000;
constexpr int64_t centralSwitchDelay = 1000000;
constexpr int64_t cameraSwitchDelay = 450000;
// The driver is asked to stop after 2.5 s. Keep a short allowance for its stop event.
constexpr int64_t scanExecutionGrace = 3500000;

int64_t workTimeout(uint16_t op)
{
    const auto kind = static_cast<Operation>(op & operationMask);
    if (kind == Operation::scan) return 7000000;
    return kind == Operation::connect || kind == Operation::channelChange ? 45000000 : 30000000;
}
}

bool Transaction::begin(Operation requested, uint8_t destination, uint32_t transaction, int64_t now, bool automatic)
{
    if (role != Role::camera || active() || !transaction || transaction <= lastId || !destination)
        return false;
    id = lastId = transaction;
    target = destination;
    operation = uint16_t(requested) | (automatic ? automaticTransaction : 0);
    cancelled = false;
    phase = Phase::request;
    deadline = now + prepareTimeout;
    nextTx = now;
    return true;
}

void Transaction::prepared(bool ok, int64_t now)
{
    if (role != Role::camera || phase != Phase::radioPrepare) return;
    phase = ok ? Phase::ready : Phase::idle;
    nextTx = now;
}

uint8_t Transaction::requestedChannel(int64_t now) const
{
    if (phase != Phase::switching || cancelled || now < switchAt || now >= deadline) return 0;
    return target;
}

void Transaction::retuned(bool ok, int64_t now)
{
    if (phase != Phase::switching) return;
    if (ok) {
        phase = Phase::arrived;
        nextTx = now;
    } else {
        cancelled = true;
    }
}

void Transaction::recovered()
{
    if (role == Role::camera && requiresRecovery()) phase = Phase::idle;
}

void Transaction::peerRebooted()
{
    if (role == Role::central) lastId = 0;
    if (switching() || phase == Phase::executing) {
        cancelled = true;
    } else {
        phase = Phase::idle;
    }
}

void Transaction::abandon(int64_t now)
{
    if (role != Role::camera) return;
    if (switching()) cancelled = true;
    else if (started()) finish(false, now);
    else if (!quiescent()) phase = Phase::idle;
}

void Transaction::finish(bool ok, int64_t now)
{
    if (role != Role::camera || phase != Phase::executing) return;
    phase = Phase::complete;
    result = ok ? success : failed;
    deadline = now + completionTimeout;
    nextTx = now;
}

void Transaction::service(bool permitted, bool synchronized, int64_t now)
{
    if (phase == Phase::idle) return;
    if (role == Role::camera && phase == Phase::executing) {
        cancelled |= !permitted || (!synchronized && !scanGrace(now)) || now >= deadline;
        return; // The owner must report actual quiescence.
    }
    if (switching() || (role == Role::central && phase == Phase::executing)) {
        cancelled |= !permitted || (!synchronized && !scanGrace(now)) || now >= deadline;
        return; // Keep the exit guard until the peer confirms actual quiescence.
    }
    if (phase == Phase::complete) {
        if (now >= deadline) phase = Phase::idle;
    } else if (now >= deadline || !permitted || !synchronized) {
        phase = Phase::idle;
    }
}

void Transaction::observe(const Message& m, bool permitted, int64_t now)
{
    const auto receivedOp = m.detail & (operationMask | automaticTransaction);
    const auto receivedResult = m.detail & resultMask;
    if (role == Role::central && m.type == Type::status) {
        // Only an authenticated, fenced status is proof that a Camera reboot or
        // cancellation has left no work outstanding.
        if (m.transaction && m.detail == channel::quiescent && !permitted) {
            phase = Phase::idle;
            lastId = 0;
        }
        return;
    }
    if (role == Role::central && m.type == Type::request && permitted &&
        (phase == Phase::idle || (phase == Phase::complete && m.transaction > lastId)) &&
        m.transaction > lastId && (m.target != m.current) == ((receivedOp & operationMask) == uint16_t(Operation::channelChange))) {
        id = lastId = m.transaction;
        operation = receivedOp;
        target = m.target;
        cancelled = false;
        phase = Phase::prepare;
        deadline = now + prepareTimeout;
        nextTx = now;
    }
    if (phase == Phase::idle || m.transaction != id || receivedOp != operation || m.target != target)
        return;
    if (role == Role::central) {
        if (phase == Phase::prepare && m.type == Type::ready && permitted) {
            const bool changeChannel = operationKind() == Operation::channelChange;
            phase = changeChannel ? Phase::switching : Phase::executing;
            switchAt = now + centralSwitchDelay;
            deadline = now + (changeChannel ? completionTimeout : workTimeout(operation));
            scanUntil = now + scanExecutionGrace;
            nextTx = now;
        } else if (phase == Phase::arrived && !cancelled && permitted && m.type == Type::confirm &&
                   receivedResult == arrived && m.current == target) {
            phase = Phase::executing;
            deadline = now + workTimeout(operation);
            nextTx = now;
        } else if (phase == Phase::executing && m.type == Type::confirm &&
                   (receivedResult == success || receivedResult == failed)) {
            phase = Phase::complete;
            result = !cancelled && now < deadline ? receivedResult : failed;
            deadline = now + completionTimeout;
            nextTx = now;
        } else if (phase == Phase::complete && m.type == Type::confirm) {
            nextTx = now;
        }
    } else if (phase == Phase::request && m.type == Type::prepare && permitted) {
        phase = operationKind() == Operation::channelChange ? Phase::radioPrepare : Phase::ready;
        nextTx = now;
    } else if (phase == Phase::ready && m.type == Type::commit && permitted) {
        const bool changeChannel = operationKind() == Operation::channelChange;
        phase = changeChannel ? Phase::switching : Phase::executing;
        switchAt = now + cameraSwitchDelay;
        deadline = now + (changeChannel ? completionTimeout : workTimeout(operation));
        scanUntil = now + scanExecutionGrace;
    } else if (phase == Phase::arrived && !cancelled && m.type == Type::confirm && permitted &&
               receivedResult == arrived && m.current == target) {
        phase = Phase::executing;
        deadline = now + workTimeout(operation);
    } else if ((phase == Phase::executing || switching()) && m.type == Type::abort) {
        cancelled = true;
        deadline = now;
    } else if (phase == Phase::complete && m.type == Type::confirm &&
               (receivedResult == success || receivedResult == failed)) {
        phase = Phase::idle;
    }
}

bool Transaction::confirming(const Message& m) const
{
    return phase == Phase::executing && !cancelled && m.transaction == id && m.target == target &&
           (m.detail & (operationMask | automaticTransaction)) == operation;
}

bool Transaction::outbound(Message& m, int64_t now)
{
    if (phase == Phase::idle || now < nextTx) return false;
    m = {};
    m.transaction = id;
    m.target = target;
    m.detail = operation;
    switch (phase) {
    case Phase::request: m.type = Type::request; break;
    case Phase::prepare: m.type = Type::prepare; break;
    case Phase::ready: m.type = Type::ready; break;
    case Phase::switching:
        if (role == Role::camera) return false;
        m.type = cancelled ? Type::abort : Type::commit;
        break;
    case Phase::arrived:
        if (cancelled && role == Role::camera) return false;
        m.type = cancelled ? Type::abort : Type::confirm;
        if (!cancelled) m.detail |= arrived;
        break;
    case Phase::executing:
        if (role == Role::camera) return false;
        if (cancelled || now >= deadline) m.type = Type::abort;
        else if (operationKind() == Operation::channelChange) {
            m.type = Type::confirm;
            m.detail |= arrived;
        } else m.type = Type::commit;
        break;
    case Phase::complete:
        m.type = Type::confirm;
        m.detail |= result;
        break;
    default: return false;
    }
    nextTx = now + retry;
    return true;
}
}
