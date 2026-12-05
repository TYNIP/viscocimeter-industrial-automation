#include "ChannelSession.h"

namespace channel {
void Session::start(uint64_t bootNonce, uint32_t centralSession)
{
    local = bootNonce;
    epoch = role == Role::central ? centralSession : 0;
}

bool Session::synchronized(int64_t now) const
{
    return remote && lastRx >= 0 && now >= lastRx && now - lastRx < leaseDuration;
}

bool Session::authorized(int64_t now, bool automatic) const
{
    const auto admitted = automatic ? automaticGrant : grant;
    return synchronized(now) && admitted >= 0 && now >= admitted && now - admitted < leaseDuration;
}

bool Session::accept(const Message& m, int64_t received, int64_t now, uint8_t actual)
{
    if (!synchronized(now) || m.sender != remote || m.receiver != local || m.session != epoch ||
        m.sequence <= accepted || m.current != actual || received < 0 || now < received ||
        now - received >= leaseDuration) return false;
    accepted = m.sequence;
    return true;
}

bool Session::stamp(Message& m, int64_t now, uint8_t actual)
{
    if (!synchronized(now) || sent == UINT32_MAX || !actual) return false;
    m.sender = local;
    m.receiver = remote;
    m.session = epoch;
    m.current = actual;
    m.sequence = ++sent;
    return true;
}

void Session::invalidate()
{
    // Retain the peer's sequence watermark while the same boot identity is installed.
    lastRx = grant = automaticGrant = quiet = heartbeatRetryAt = -1;
}

void Session::retryHeartbeat(int64_t now)
{
    // Regenerate permissions and sequence at dispatch. At most one early retry per interval.
    if (heartbeatRetryAt<0 && synchronized(now)) heartbeatRetryAt=now+60000;
}

void Session::fence(uint32_t id)
{
    if (exitFence == id) return;
    exitFence = id;
    quiet = -1;
    lastTx = -1;
}

void Session::clearFence()
{
    fence(0);
}

int64_t Session::quiescentAfter(int64_t now) const
{
    return exitFence && synchronized(now) ? quiet : -1;
}

void Session::observe(const Message& m, int64_t received, int64_t now, uint8_t actual,
                      uint32_t challenge)
{
    if (!local || m.current != actual || received < 0 || now < received ||
        now - received >= leaseDuration) return;

    const bool healthy = synchronized(now);
    if (m.type == Type::hello) {
        if (healthy || (m.receiver && m.receiver != local)) return;
        if (role == Role::central) {
            if (!challenge) return;
            if (candidate != m.sender || proof != m.transaction) {
                candidate = m.sender;
                proof = m.transaction;
                epoch = challenge;
            }
        } else {
            if (m.receiver) {
                if (candidate != m.sender || !probe || m.transaction != probe) return;
                proof = m.transaction;
                candidateEpoch = m.session;
            } else if (candidate != m.sender || !probe || proof) {
                // An unaddressed beacon can follow a lost bootstrap STATUS. Restart HELLO
                // with a fresh challenge instead of repeating a CONFIRM Central has forgotten.
                if (!challenge) return;
                candidate = m.sender;
                probe = challenge;
                proof = 0;
            }
        }
        challengePending = true;
        return;
    }

    if (m.receiver != local) return;
    if (role == Role::central && !healthy && m.type == Type::confirm && m.detail == bootstrap &&
        m.sender == candidate && m.session == epoch && proof && m.transaction == proof &&
        (m.sender != remote || m.sequence > accepted)) {
        remote = m.sender;
        candidate = proof = 0;
        challengePending = false;
        accepted = m.sequence;
        lastRx = received;
        lastTx = -1;
        return;
    }
    if (m.type != Type::status) return;
    if (!healthy && role == Role::camera && m.sender == candidate && m.session == candidateEpoch &&
        proof && !challengePending) {
        if (remote != m.sender || epoch != m.session) accepted = 0;
        remote = m.sender;
        epoch = m.session;
        candidate = 0;
        probe = proof = 0;
        observedFence = 0;
    }
    if (!remote || m.sender != remote || m.session != epoch || m.sequence <= accepted) return;
    accepted = m.sequence;
    lastRx = received;
    if (role == Role::camera) {
        grant = (m.detail & permitted) ? received : -1;
        automaticGrant = (m.detail & automaticPermission) ? received : -1;
        observedFence = m.detail == fenced ? m.transaction : 0;
    } else if (exitFence) {
        if (m.transaction == exitFence && m.detail == quiescent) {
            if (quiet < 0) quiet = received;
        } else {
            quiet = -1;
        }
    }
}

bool Session::outbound(Message& m, int64_t now, uint8_t actual, bool localPermission, bool cameraIdle, bool automatic, bool protectedScan)
{
    if (!local || sent == UINT32_MAX || !actual) return false;
    // A protected scan can span an intentional radio interruption.
    const bool ready = synchronized(now) || (protectedScan && remote && lastRx >= 0);
    const uint16_t detail = role == Role::central
        ? (exitFence ? fenced : ((localPermission ? permitted : 0) | (automatic ? automaticPermission : 0)))
        : (cameraIdle ? quiescent : 0);
    const bool regularDue=lastTx<0 || now-lastTx>=statusInterval || (ready && detail!=lastDetail);
    const bool retryDue=ready && heartbeatRetryAt>=0 && now>=heartbeatRetryAt;
    if (!challengePending && !regularDue && !retryDue) return false;
    // A second failure waits for the next ordinary heartbeat.
    heartbeatRetryAt=retryDue && !regularDue ? INT64_MAX : -1;

    m = {};
    m.sender = local;
    m.current = actual;
    if (ready) {
        m.type = Type::status;
        m.session = epoch;
        m.receiver = remote;
        m.detail = detail;
        m.transaction = role == Role::central ? exitFence : observedFence;
    } else if (role == Role::central) {
        m.type = Type::hello;
        m.session = epoch;
        m.receiver = candidate;
        m.transaction = proof;
        // Also publish unaddressed beacons so a new Camera boot can answer.
        if (!challengePending && candidate) {
            m.receiver = 0;
            m.transaction = 0;
        }
    } else if (candidate) {
        m.type = proof ? Type::confirm : Type::hello;
        m.session = proof ? candidateEpoch : 0;
        m.receiver = candidate;
        m.transaction = proof ? proof : probe;
        m.detail = proof ? bootstrap : 0;
    } else {
        return false;
    }
    challengePending = false;
    lastDetail = detail;
    lastTx = now;
    m.sequence = ++sent;
    return true;
}
}
