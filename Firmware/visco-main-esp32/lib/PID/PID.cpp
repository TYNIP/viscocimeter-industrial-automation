#include "PID.h"
#include <algorithm>
#include <cmath>
#include <limits>

PID::PID() = default;
PID::~PID() = default;

void PID::setup(const float gains[3], float dt)
{
    _kp = gains[0];
    _ki = gains[1];
    _kd = gains[2];
    _dt = dt;
    _integral = 0;
    _prev_error = 0;
}

float PID::calculate(float error)
{
    return calculate(error, _dt, -std::numeric_limits<float>::max(), std::numeric_limits<float>::max());
}

float PID::calculate(float error, float dt, float lower, float upper)
{
    if (!std::isfinite(error) || !std::isfinite(dt) || dt <= 0 ||
        !std::isfinite(lower) || !std::isfinite(upper) || lower > upper ||
        !std::isfinite(_kp) || !std::isfinite(_ki) || !std::isfinite(_kd) ||
        _kp < 0 || _ki < 0 || _kd < 0)
        return std::numeric_limits<float>::quiet_NaN();

    // Dani's trapezoidal integration and +/-100 percentage-point integral limit.
    // Electrical duty limits must be enforced separately by the qualified drive.
    const double previousIntegral = _integral;
    if (_ki > 0) {
        const double bound = 100.0 / _ki;
        const double area = 0.5 * dt * (double(error) + _prev_error);
        _integral = std::clamp(_integral + area, -bound, bound);
    } else {
        _integral = 0;
    }

    const double pd = double(_kp) * error + double(_kd) * (double(error) - _prev_error) / dt;
    const double proposed = pd + _ki * _integral;
    // Keep the part of this integration step that reaches the duty limit.
    // If P+D already saturates, prevent further windup and allow unwinding.
    if (proposed > upper && _integral > previousIntegral)
        _integral = std::max(previousIntegral, (upper - pd) / _ki);
    else if (proposed < lower && _integral < previousIntegral)
        _integral = std::min(previousIntegral, (lower - pd) / _ki);
    const double result = pd + _ki * _integral;
    _prev_error = error;
    if (std::abs(result) > std::numeric_limits<float>::max())
        return std::numeric_limits<float>::quiet_NaN();
    return std::clamp(static_cast<float>(result), lower, upper);
}
