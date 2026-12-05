#pragma once
#include <cmath>
#include <cstdint>

namespace visc {
constexpr uint32_t startupMs=10000;
// Existing LiveData entry point. A fixed-drive spindle has no regulated RPM band.
inline bool rotationInBand(int spindle,double rpm) {
    return spindle>=0 && spindle<3 && std::isfinite(rpm) && rpm!=0.0;
}
}
