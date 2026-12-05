#pragma once

#include <cstdint>
#include "SimpleGPIO.h"

class SimpleBuzzer
{
public:
    enum Type { ACTIVE, PASSIVE };
    enum Tone { CLICK, SUCCESS, WARNING, ERROR, START, FINISH, STOP, ALARM };

    enum Procedure { SILENT, CAL_AIR, CAL_LIQUID, MEASURE, WATER };

    // PASSIVE reserva LEDC de baja velocidad, temporizador 0 y canal 0.
    bool setup(int pin, Type type, bool activeHigh = true);
    void on();
    void off();
    void beep(uint32_t durationMs);
    void play(Tone tone);
    void stop();
    void update(Procedure acquisition = SILENT, uint32_t elapsedMs = 0);
    bool isPlaying() const;

private:
    bool safetyTone() const;
    void setOutput(bool enabled, uint16_t frequency = 2000);

    SimpleGPIO gpio_;
    Type type_ = ACTIVE;
    bool activeHigh_ = true;
    bool ready_ = false;
    bool playing_ = false;
    bool repeat_ = false;
    const uint16_t* pattern_ = nullptr;
    Procedure procedure_ = SILENT, silenced_ = SILENT;
    uint16_t pwmHz_ = 2000, noteHz_ = 0;
    uint8_t step_ = 0;
    int64_t deadlineUs_ = 0;
};
