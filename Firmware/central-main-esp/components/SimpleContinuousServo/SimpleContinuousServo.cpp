#include "SimpleContinuousServo.h"

void SimpleContinuousServo::begin(uint8_t pin, uint8_t channel)
{
    _timer_config.frequency = _frequency_hz;
    _started = _pwm.setupChecked(pin, channel, &_timer_config);
    stop();
}

bool SimpleContinuousServo::setCalibration(uint16_t min_us, uint16_t stop_us, uint16_t max_us)
{
    if (!(min_us < stop_us && stop_us < max_us))
        return false;

    _min_us = min_us;
    _stop_us = stop_us;
    _max_us = max_us;

    if (_started)
        stop();

    return true;
}

void SimpleContinuousServo::setSpeed(int speed_percent)
{
    if (!_started)
        return;

    if (speed_percent > 100)
        speed_percent = 100;
    else if (speed_percent < -100)
        speed_percent = -100;

    if (_direction_reversed)
        speed_percent = -speed_percent;

    if (speed_percent == 0)
    {
        stop();
    }
    else if (speed_percent > 0)
    {
        const uint16_t pulse_us = _stop_us +
            static_cast<uint16_t>((_max_us - _stop_us) * speed_percent / 100);
        writePulse(pulse_us);
    }
    else
    {
        const uint16_t pulse_us = _stop_us -
            static_cast<uint16_t>((_stop_us - _min_us) * (-speed_percent) / 100);
        writePulse(pulse_us);
    }
}

void SimpleContinuousServo::stop()
{
    writePulse(_stop_us);
}

void SimpleContinuousServo::writeMicroseconds(uint16_t pulse_us)
{
    writePulse(pulse_us);
}

bool SimpleContinuousServo::validPositionalRange(int min_us, int max_us)
{
    constexpr uint32_t levels = 1u << LEDC_TIMER_13_BIT;
    return min_us > 0 && min_us < max_us && max_us < 20000 &&
           (min_us * levels + 19999) / 20000 < max_us * levels / 20000;
}

bool SimpleContinuousServo::beginPositional(uint8_t pin, uint8_t channel, uint16_t min_us, uint16_t max_us)
{
    if (_started || !validPositionalRange(min_us, max_us)) return false;
    _timer_config.frequency = _frequency_hz;
    _timer_config.bit_resolution = LEDC_TIMER_13_BIT;
    _min_us = min_us;
    _max_us = max_us;
    _started = _pwm.setupChecked(pin, channel, &_timer_config);
    return _started;
}

bool SimpleContinuousServo::writeMicrosecondsChecked(uint16_t pulse_us)
{
    if (!_started || pulse_us < _min_us || pulse_us > _max_us) return false;
    const uint32_t ticks = 1u << _timer_config.bit_resolution;
    const uint32_t period = 1000000u / _frequency_hz;
    const uint32_t low = (_min_us * ticks + period - 1) / period;
    const uint32_t high = _max_us * ticks / period;
    if (low > high) return false;
    uint32_t duty = (pulse_us * ticks + period / 2) / period;
    if (duty < low) duty = low;
    if (duty > high) duty = high;
    return _pwm.setDigitalLevelChecked(duty);
}

bool SimpleContinuousServo::disableSignal()
{
    return !_started || _pwm.disableSignal();
}

void SimpleContinuousServo::setDirectionReversed(bool reversed)
{
    _direction_reversed = reversed;
}

void SimpleContinuousServo::writePulse(uint16_t pulse_us)
{
    if (!_started)
        return;

    if (pulse_us < _min_us)
        pulse_us = _min_us;
    else if (pulse_us > _max_us)
        pulse_us = _max_us;

    // Convierte ancho de pulso a porcentaje del periodo PWM de 50 Hz.
    const float duty_percent =
        static_cast<float>(pulse_us) * _frequency_hz / 10000.0f;
    _pwm.setDuty(duty_percent);
}
