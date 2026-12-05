#include "ClassificationServo.h"

#include "SimpleContinuousServo.h"
#include "config/definitions.h"
#include "esp_log.h"
#include <algorithm>

namespace {
using extension::Classification;
using extension::ResultCode;
using ClassificationServo::Target;

SimpleContinuousServo servo[2];
std::array<Target, 2> routes[3]{};
ResultCode configuration = ResultCode::Unconfigured;
ClassificationServo::Position memory;

bool resolve(const ServoCalibration& c, int requestedDeg, Target& target)
{
    if (requestedDeg == SERVO_UNSET || c.zeroDeg == SERVO_UNSET || c.minDeg == SERVO_UNSET ||
        c.maxDeg == SERVO_UNSET || c.minDeg >= c.maxDeg || c.zeroDeg < c.minDeg || c.zeroDeg > c.maxDeg ||
        !SimpleContinuousServo::validPositionalRange(c.minUs, c.maxUs)) return false;

    const int64_t offset = int64_t(requestedDeg) - SERVO_NEUTRAL_DEG;
    const int64_t angle = c.zeroDeg + (c.reversed ? -offset : offset);
    if (angle < c.minDeg || angle > c.maxDeg) return false;
    const int64_t span = int64_t(c.maxDeg) - c.minDeg;
    const int us = c.minUs + ((angle - c.minDeg) * (c.maxUs - c.minUs) + span / 2) / span;

    // Match the positional driver's nearest tick and its inward rounding at the safety limits.
    constexpr int ticks = 8192, periodUs = 20000;
    const int duty = (us * ticks + periodUs / 2) / periodUs;
    const int first = (c.minUs * ticks + periodUs - 1) / periodUs;
    const int last = c.maxUs * ticks / periodUs;
    target = {int(angle), uint16_t(us), uint16_t(std::clamp(duty, first, last))};
    return true;
}
}

namespace ClassificationServo {
ResultCode setup(const ServoCalibration (&calibration)[2], const int (&high)[2],
                 const int (&low)[2], const int (&waste)[2])
{
    const int* targets[] = {high, low, waste};
    configuration = ResultCode::Unconfigured;
    for (unsigned c = 0; c < 3; ++c) {
        for (unsigned i = 0; i < 2; ++i) {
            if (!resolve(calibration[i], targets[c][i], routes[c][i])) return configuration;
        }
        for (unsigned prev = 0; prev < c; ++prev) {
            bool samePair = true;
            for (unsigned i = 0; i < 2; ++i) {
                const auto& a = routes[prev][i];
                const auto& b = routes[c][i];
                if (a.duty != b.duty) samePair = false;
                else if (a.degrees != b.degrees) return configuration;
            }
            if (samePair) return configuration;
        }
    }

    constexpr gpio_num_t pins[] = {SERVO_1_PIN, SERVO_2_PIN};
    for (unsigned i = 0; i < 2; ++i) {
        if (!servo[i].beginPositional(pins[i], i, calibration[i].minUs, calibration[i].maxUs)) {
            configuration = ResultCode::GpioError;
            disable();
            return configuration;
        }
    }
    return configuration = ResultCode::Ok;
}

bool disable()
{
    const bool first = servo[0].disableSignal();
    const bool second = servo[1].disableSignal();
    if (!first || !second) memory.output = Classification::Unknown;
    else if (memory.output != Classification::Unknown) memory.output = Classification::None;
    return first && second;
}

const Position& position() { return memory; }
Classification applied() { return memory.output; }

ResultCode apply(Classification category)
{
    if (category < Classification::High || category > Classification::Waste) return ResultCode::Unsupported;
    if (configuration != ResultCode::Ok) return configuration;
    if (memory.valid() && memory.lastCommand == category) return ResultCode::Ok;
    const auto& pair = routes[unsigned(category) - unsigned(Classification::High)];
    if (!servo[0].writeMicrosecondsChecked(pair[0].pulseUs) || !servo[1].writeMicrosecondsChecked(pair[1].pulseUs)) {
        disable();
        memory.output = Classification::Unknown;
        return ResultCode::GpioError;
    }
    memory = {category, pair, category};
    ESP_LOGI("Servo", "%s deg=%d,%d duty=%u,%u", extension::classificationName(category),
             pair[0].degrees, pair[1].degrees, unsigned(pair[0].duty), unsigned(pair[1].duty));
    return ResultCode::Ok;
}
}
