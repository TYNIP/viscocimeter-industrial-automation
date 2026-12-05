#pragma once

#include "config/settings.h"
#include "IoT/ExtensionLink.h"
#include "IoT/ExtensionSignals.h"
#include <array>

namespace ClassificationServo {
struct Target {
    int degrees{};
    uint16_t pulseUs{};
    uint16_t duty{}; // 50 Hz, 13-bit LEDC ticks.
};

struct Position {
    extension::Classification lastCommand = extension::Classification::None;
    std::array<Target, 2> targets{};
    extension::Classification output = extension::Classification::None;

    bool valid() const { return output == lastCommand && output != extension::Classification::None; }
};

extension::ResultCode setup(const ServoCalibration (&calibration)[2], const int (&high)[2],
                            const int (&low)[2], const int (&waste)[2]);
extension::ResultCode apply(extension::Classification category);
bool disable();
extension::Classification applied();
const Position& position();
}
