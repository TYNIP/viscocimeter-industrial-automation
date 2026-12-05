#pragma once
#include "Communication/PidLimits.h"
#include "PID.h"
#include "QuadratureEncoder.h"
#include "SimplePWM.h"
#include <cstdint>

// The Viscometer foreground loop owns the three PWM channels and their encoders.
class SpindlePid {
public:
    const char* admission(const visc::PidParameters& request) const;
    const char* applyAdmitted(const visc::PidParameters&, const uint8_t pins[3],
                      const bool encoderOK[3], QuadratureEncoder encoders[3], int64_t nowUs);
    const char* update(QuadratureEncoder encoders[3], int64_t nowUs);
    bool stop(const uint8_t pins[3], QuadratureEncoder encoders[3]);
    int mask() const { return attached_; }
    int observed() const { return observed_; }
    uint32_t sampleMs() const;
    float error(unsigned i) const { return axis_[i].error; }
private:
    struct Axis {
        SimplePWM pwm;
        PID pid;
        int64_t started=0, changedAt=0, sampled=0;
        uint32_t duty=0;
        int direction=0;
        float error=0;
    } axis_[3];
    visc::PidParameters settings_{};
    bool timerReady_=false;
    int attached_=0, observed_=0;
    int64_t lastTick_=0;
    bool release(unsigned, uint8_t, QuadratureEncoder&);
};
