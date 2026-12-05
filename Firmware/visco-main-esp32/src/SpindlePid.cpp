#include "SpindlePid.h"
#include "config/ViscRotation.h"
#include "esp_log.h"
#include <algorithm>
#include <cmath>

namespace {
constexpr uint32_t frequency = 20000, resolution = 8, fullScale = 1u << resolution;
constexpr int64_t sampleUs = 10000; // Dani's nominal control interval.
}

const char* SpindlePid::admission(const visc::PidParameters& p) const {
    const char* why=visc::machinePidLimits().reason(p);
    ESP_LOGI("Viscometer","PID request mask=%d targets=%.9g,%.9g,%.9g gains=%.9g,%.9g,%.9g admission=%s",
             p.mask(),p.target[0],p.target[1],p.target[2],p.gains[0],p.gains[1],p.gains[2],why ? why : "OK");
    return why;
}

bool SpindlePid::release(unsigned i, uint8_t gpio, QuadratureEncoder& encoder) {
    const int bit=1<<i;
    if (!(attached_&bit)) return true;
    auto& a=axis_[i];
    // Preload the GPIO latch while LEDC still owns the pad, stop at idle LOW,
    // then restore the IDF GPIO matrix route and validate LOW on the pin.
    gpio_config_t io{};
    io.pin_bit_mask=1ULL<<gpio;
    io.mode=GPIO_MODE_INPUT_OUTPUT;
    const auto pin=static_cast<gpio_num_t>(gpio);
    const bool latch=gpio_set_level(pin,0)==ESP_OK;
    const bool stopped=a.pwm.stopLow();
    const bool routed=gpio_config(&io)==ESP_OK;
    const bool low=gpio_get_level(pin)==0;
    encoder.endRotation();
    a.pid.setup(settings_.gains,0.01f);
    a.sampled=0;
    a.error=0;
    observed_ &= ~bit;
    if (!(latch && stopped && routed && low)) return false;
    attached_ &= ~bit;
    return true;
}

bool SpindlePid::stop(const uint8_t pins[3], QuadratureEncoder encoders[3]) {
    bool ok=true;
    for (unsigned i=0;i<3;++i) ok=release(i,pins[i],encoders[i]) && ok;
    settings_={};
    return ok;
}

const char* SpindlePid::applyAdmitted(const visc::PidParameters& next,const uint8_t pins[3],
                              const bool encoderOK[3],QuadratureEncoder encoders[3],int64_t now) {
    const auto& limits=visc::machinePidLimits();
    const int wanted=next.mask();
    for (unsigned i=0;i<3;++i) {
        if ((wanted & (1<<i)) && !encoderOK[i]) return "ENCODER";
        if (!(wanted & (1<<i)) && !release(i,pins[i],encoders[i])) return "HARDWARE";
    }
    const int starting=wanted & ~attached_;
    const bool resetGains=!std::equal(next.gains,next.gains+3,settings_.gains);
    if (!attached_) lastTick_=now;
    for (unsigned i=0;i<3;++i) {
        const int bit=1<<i;
        if (!(wanted&bit)) continue;
        auto& a=axis_[i];
        if (!(attached_&bit)) {
            if (gpio_get_level(static_cast<gpio_num_t>(pins[i]))!=0) return "HARDWARE";
            attached_|=bit; // Cleanup also restores a partially configured pin.
            if (!a.pwm.setup(pins[i],i,0,resolution,frequency,LEDC_TIMER_0,
                             LEDC_LOW_SPEED_MODE,LEDC_INTR_DISABLE,!timerReady_)) return "HARDWARE";
            timerReady_=true;
            a.duty=static_cast<uint32_t>(std::ceil(fullScale*limits.minDuty[i]/100.0f));
            a.started=now; a.sampled=0; a.direction=0;
            encoders[i].beginRotation();
        }
        if ((starting&bit) || resetGains || next.target[i]!=settings_.target[i]) {
            a.pid.setup(next.gains,0.01f);
            a.sampled=0; a.changedAt=now;
            observed_&=~bit;
        }
    }
    // All requested channels must initialize at duty zero before the first starts.
    for (unsigned i=0;i<3;++i) {
        if ((starting&(1<<i)) && !axis_[i].pwm.setDigitalLevel(axis_[i].duty)) return "HARDWARE";
    }
    settings_=next;
    return nullptr;
}

const char* SpindlePid::update(QuadratureEncoder encoders[3],int64_t now) {
    if (!attached_ || now-lastTick_<sampleUs) return nullptr;
    const float dt=(now-lastTick_)/1000000.0f;
    lastTick_=now;
    const auto& limits=visc::machinePidLimits();
    for (unsigned i=0;i<3;++i) {
        const int bit=1<<i;
        if (!(attached_&bit)) continue;
        auto& a=axis_[i];
        if (now-a.started<sampleUs) continue; // Wait for the first PWM register latch.
        if (!a.pwm.matches(a.duty)) return "HARDWARE";
        if (!a.direction && now-a.started>=int64_t(visc::startupMs)*1000) return "NO_ROTATION";
        const auto m=encoders[i].rotation();
        if (m.broken) return "RPM_LOST";
        if (!m.moving || !m.measuredAtUs || !std::isfinite(m.rpm) || !m.rpm) {
            if (a.direction) return "RPM_LOST";
            continue; // Only the qualified minimum drive is applied during startup.
        }
        const int direction=m.rpm>0 ? 1 : -1;
        if (a.direction && direction!=a.direction) return "RPM_LOST";
        a.direction=direction;
        const auto rpm=std::abs(m.rpm); // MOSFET is unidirectional; retain signed RPM in DATA.
        if (rpm>limits.maxRpm[i]) return "PID_OVERSPEED";
        if (m.measuredAtUs<a.changedAt) continue;
        a.error=settings_.target[i]-float(rpm);
        // Keep the start-duty bias, but allow signed PID correction down to zero drive.
        const float bias=limits.minDuty[i];
        const auto effort=a.pid.calculate(a.error,dt,-bias,limits.maxDuty[i]-bias);
        if (!std::isfinite(effort)) return "PID_RANGE";
        const auto upper=uint32_t(std::floor(fullScale*limits.maxDuty[i]/100.0f));
        const auto duty=std::min(uint32_t((bias+effort)*fullScale/100.0f),upper);
        if (duty!=a.duty && !a.pwm.setDigitalLevel(duty)) return "HARDWARE";
        a.duty=duty;
        a.sampled=m.measuredAtUs;
        observed_|=bit;
    }
    return nullptr;
}

uint32_t SpindlePid::sampleMs() const {
    int64_t oldest=INT64_MAX;
    for (unsigned i=0;i<3;++i) if (observed_&(1<<i)) oldest=std::min(oldest,axis_[i].sampled);
    return oldest==INT64_MAX ? 0 : static_cast<uint32_t>(oldest/1000);
}
