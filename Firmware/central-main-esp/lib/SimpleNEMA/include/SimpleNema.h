#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

class SimpleNEMA {
public:
    enum class Travel { SEEK, READY, FAULT };
    enum class Block { NONE, LOWER_LIMIT, UPPER_LIMIT, NOT_HOMED, SWITCH_SETTLING, GPIO_FAULT, TIMER_FAULT };

    struct TravelLimits {
        gpio_num_t lowerSwitch = GPIO_NUM_NC;
        bool positiveIsUp = true;
        int maxSteps = 0;
        int homingSpeed = 0;
    };
    struct TravelStatus {
        int64_t steps;
        bool referenced;
        bool fault;
        bool limitHigh;
        bool moving;
        int request; // +1 sube, -1 baja.
        bool dirHigh;
        Travel stage;
        Block blocked;
        bool lowerConfirmed; // Debounced contact at the established zero.
    };

    bool setup(gpio_num_t stepPin, gpio_num_t dirPin, bool invertDirection = false,
               const TravelLimits* limits = nullptr, int acceleration = 6000);

    void setSpeed(int stepsPerSecond);
    // Fecha límite absoluta de esp_timer_get_time(); 0 conserva la consigna sin caducidad.
    void setSpeed(int stepsPerSecond, int64_t deadlineUs);
    // Conteo de pulsos completos, con velocidad firmada y un plazo absoluto de supervisión.
    bool moveSteps(uint32_t pulses, int stepsPerSecond, int64_t deadlineUs);
    bool refreshMoveDeadline(int64_t deadlineUs);
    bool moveCompleted() const;
    // Successful STEP rising edges in the most recent finite move, including after STOP.
    uint32_t movePulseCount() const;
    void stop();
    bool isMoving() const;
    TravelStatus travelStatus() const;

    void end();

    static constexpr int MAX_SPEED = 5000;
    static constexpr int PULSE_US = 10;    // ancho HIGH del pulso

private:
    static bool onAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t* event, void* arg);
    void tick();
    int motionRate(int64_t nowUs);
    void planStep(uint64_t phase, uint64_t count);
    bool armAlarm(uint64_t count);
    void checkTravel(int64_t nowUs, bool high);
    Block travelBlock(int64_t nowUs) const;
    void inhibitTravelMotion(Block reason);
    bool dirHigh(int command) const { return (command > 0) != invertDirection_; }
    bool goingUp(int command) const { return dirHigh(command) == dirHigh(limits_.positiveIsUp ? 1 : -1); }

    gpio_num_t stepPin_ = GPIO_NUM_NC;
    gpio_num_t dirPin_ = GPIO_NUM_NC;
    bool invertDirection_ = false;
    bool ready_ = false;
    gptimer_handle_t timer_ = nullptr;

    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    int speed_ = 0;
    uint32_t stepsLeft_ = 0;
    uint32_t movePulseCount_ = 0;
    bool moveCompleted_ = false;
    int64_t deadlineUs_ = 0;
    int acceleration_ = 0;
    uint64_t nextStep_ = 0;
    uint32_t rateMilli_ = 0;
    uint32_t accelerationRemainder_ = 0;
    int periodRate_ = 0;
    int periodRemainder_ = 0;

    TravelLimits limits_;
    Travel travel_ = Travel::SEEK;
    int64_t position_ = 0;
    int64_t switchChangedUs_ = 0;
    int blockedSign_ = 0;
    int requestSign_ = 0;
    Block blocked_ = Block::NONE;
    bool switchHigh_ = false;
    bool contactLatched_ = false;
};
