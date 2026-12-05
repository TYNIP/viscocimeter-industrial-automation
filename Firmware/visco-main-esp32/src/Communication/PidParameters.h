#pragma once

#include <cmath>

namespace visc {
struct PidParameters {
    float target[3]{}, gains[3]{};
    int enableMask=-1; // Legacy SPP requests derive enables from positive targets.
    int mask() const {
        if (enableMask!=-1) return enableMask;
        return (target[0]>0 ? 1 : 0) | (target[1]>0 ? 2 : 0) | (target[2]>0 ? 4 : 0);
    }
    bool valid() const {
        if (enableMask < -1 || enableMask > 7) return false;
        const int enabled=mask();
        for (unsigned i=0;i<3;++i) {
            if (!std::isfinite(target[i]) || target[i]<0 ||
                !std::isfinite(gains[i]) || gains[i]<0 ||
                ((enabled & (1<<i)) && target[i]==0)) return false;
        }
        return !enabled || gains[0]>0 || gains[1]>0 || gains[2]>0;
    }
};
}
