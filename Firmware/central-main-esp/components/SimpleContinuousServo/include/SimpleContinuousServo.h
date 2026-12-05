#ifndef SIMPLE_CONTINUOUS_SERVO_H
#define SIMPLE_CONTINUOUS_SERVO_H

#include "SimplePWM.h"

class SimpleContinuousServo
{
public:

    void begin(uint8_t pin, uint8_t channel = 0);

    bool setCalibration(uint16_t min_us, uint16_t stop_us, uint16_t max_us);

    void setSpeed(int speed_percent);

    void stop();

    void writeMicroseconds(uint16_t pulse_us);

    // Positional use: attach at zero duty. Neither attachment nor disable sends a neutral pulse.
    static bool validPositionalRange(int min_us, int max_us);
    bool beginPositional(uint8_t pin, uint8_t channel, uint16_t min_us, uint16_t max_us);
    bool writeMicrosecondsChecked(uint16_t pulse_us);
    bool disableSignal();

    void setDirectionReversed(bool reversed);

private:
    TimerConfig _timer_config;
    SimplePWM _pwm;
    uint16_t _min_us = 1000;
    uint16_t _stop_us = 1500;
    uint16_t _max_us = 2000;
    uint32_t _frequency_hz = 50;
    bool _started = false;
    bool _direction_reversed = false;

    void writePulse(uint16_t pulse_us);
};

#endif 
