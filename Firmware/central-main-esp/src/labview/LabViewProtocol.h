#pragma once
#include <cstddef>
#include <limits>
#include "../../../visc-main-esp/src/Communication/PidParameters.h"

namespace labview {
struct Input {
    int mode{}, spindle{}, state{}, motor[3]{}, fan{}, pump{};
    int right{}, left{}, up{}, down{}, manual{}, automatic{}, cycle[4]{};
    double target[3]{}, kp{}, ki{}, kd{};
    visc::PidParameters regulation() const;
};

constexpr double unavailable = std::numeric_limits<double>::quiet_NaN();
struct Output {
    int viscosity{-1};
    double temperature{unavailable}, rpm[3]{unavailable, unavailable, unavailable};
    double error[3]{unavailable, unavailable, unavailable};
    int motor[3]{-1,-1,-1}, fan{-1}, pump{-1}, spindle{-1};
    int storage[3]{-1,-1,-1}, rgb[3]{-1,-1,-1};
};

enum class Rx { None, Frame, Invalid, Fault };
constexpr std::size_t inputCapacity = 256;
constexpr std::size_t outputCapacity = 384;

const char* regulationRejection(const Input& in);
bool parse(const char* data, std::size_t size, Input& out);
std::size_t format(const Output& snapshot, char* buffer, std::size_t size);
struct Framer {
    Rx feed(char byte, Input& result);
    void clear();
private:
    char bytes[inputCapacity]{};
    std::size_t used{};
    bool dropping{};
};
}
