#pragma once
#include "config/settings.h"
#include <cmath>
#include <cstdint>

// Central owns this trace. Dates from the two ESP32 clocks have distinct origins.
struct Measurement {
    enum Phase { Idle, WaitingEvidence, WaitingSample, Collecting, CheckingOff, Complete, Invalid, StopUnconfirmed };
    Phase phase = Idle;
    uint32_t epoch = 0, operation = 0, spindle = 0;
    uint32_t started = 0, firstAcquired = 0, lastAcquired = 0, lastId = 0;
    struct Clock { uint32_t peer=0, sent=0, received=0; bool known=false; } clock;
    bool coverage = true;
    unsigned count = 0;
    // 2 Hz instrument publication, plus room for boundary jitter.
    float trace[MEASUREMENT_WINDOW_MS / 500 + 4]{};
    uint16_t elapsedMs[sizeof(trace)/sizeof(trace[0])]{};
    double sum = 0, mean = NAN;

    bool unfinished() const { return phase == WaitingEvidence || phase == WaitingSample || phase == Collecting; }
    void invalidate() {
        count = 0;
        sum = 0;
        mean = NAN;
        phase = Invalid;
    }
    void interrupt() {
        if (unfinished()) invalidate();
        else if (phase == CheckingOff) phase = StopUnconfirmed;
    }
    bool accept(uint32_t session, uint32_t transaction, unsigned source, uint32_t id,
                uint32_t acquired, uint32_t received, uint32_t now, double value, bool rotationValid) {
        if ((phase != WaitingSample && phase != Collecting) || session != epoch || transaction != operation ||
            source != spindle || !id || id <= lastId || !std::isfinite(value) || value < 0 || !clock.known) return false;
        // PONG's peer timestamp occurred between our PING TX and PONG RX. Use the
        // earliest possible acquisition to bound age, including transport buffering.
        const uint32_t earliest = clock.sent + (acquired - clock.peer);
        if (now - clock.received >= MEASUREMENT_FRESH_MS || now - received >= MEASUREMENT_FRESH_MS ||
            int32_t(received - earliest) < -1 || int32_t(now - earliest) >= int32_t(MEASUREMENT_FRESH_MS)) return false;
        if (phase == WaitingSample) {
            phase = Collecting;
            started = received;
            firstAcquired = acquired;
        } else {
            if (now - started >= MEASUREMENT_WINDOW_MS || acquired - firstAcquired >= MEASUREMENT_WINDOW_MS ||
                int32_t(acquired - lastAcquired) <= 0) return false;
            if (acquired - lastAcquired > MEASUREMENT_MAX_GAP_MS) coverage = false;
        }
        if (!rotationValid) { invalidate(); return false; }
        if (count == sizeof(trace)/sizeof(trace[0])) { coverage = false; return false; }
        lastAcquired = acquired;
        lastId = id;
        elapsedMs[count] = uint16_t(acquired - firstAcquired);
        trace[count++] = float(value);
        sum += value;
        return true;
    }
    void close() {
        if (count >= MEASUREMENT_MIN_SAMPLES && coverage &&
            MEASUREMENT_WINDOW_MS - (lastAcquired - firstAcquired) <= MEASUREMENT_MAX_GAP_MS)
            mean = sum / count;
        phase = CheckingOff;
    }
};
