#pragma once

#include "PidParameters.h"

namespace visc {
// Per-drive commissioning bounds for the manually set shared supply.
struct PidLimits {
    float maxRpm[3]{}, maxGains[3]{}, minDuty[3]{}, maxDuty[3]{};
    unsigned simultaneous{};
    const char* reason(const PidParameters& p) const {
        if (!p.valid()) return "PID_RANGE";
        const unsigned mask=p.mask();
        const unsigned requested=(mask & 1u)+((mask >> 1) & 1u)+((mask >> 2) & 1u);
        if (!requested) return nullptr; // A checked stop requires no drive qualification.
        if (!simultaneous || simultaneous > 3) return "PID_UNAVAILABLE";
        if (requested > simultaneous) return "PID_RANGE";
        for (unsigned i = 0; i < 3; ++i) {
            if (!std::isfinite(maxGains[i]) || maxGains[i] < 0) return "PID_UNAVAILABLE";
            if (p.gains[i] > maxGains[i]) return "PID_RANGE";
            if (!(mask & (1u<<i))) continue;
            if (!(std::isfinite(maxRpm[i]) && maxRpm[i] > 0 &&
                  std::isfinite(minDuty[i]) && minDuty[i] > 0 &&
                  std::isfinite(maxDuty[i]) && maxDuty[i] >= minDuty[i] && maxDuty[i] <= 100))
                return "PID_UNAVAILABLE";
            if (std::ceil(256.0f*minDuty[i]/100.0f) > std::floor(256.0f*maxDuty[i]/100.0f))
                return "PID_UNAVAILABLE"; // The approved interval must contain a physical timer tick.
            if (p.target[i] > maxRpm[i]) return "PID_RANGE";
        }
        return nullptr;
    }
    bool allows(const PidParameters& p) const { return reason(p) == nullptr; }
};

// The upstream 12% start duty is labeled for bench adjustment. No measured
// switching envelope or nonzero gain bounds for this assembly have been supplied.
inline constexpr PidLimits productionPidLimits{};
const PidLimits& machinePidLimits();
}
