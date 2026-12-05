#include "SimpleNema.h"

#include "esp_err.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

namespace {
constexpr int64_t SWITCH_DEBOUNCE_US = 20000;
constexpr int TIMER_HZ = 1000000;
constexpr int CHECK_US = 1000;
constexpr int MIN_ALARM_US = 20;
constexpr uint32_t START_RATE = 100;
}

bool SimpleNEMA::setup(gpio_num_t stepPin, gpio_num_t dirPin, bool invertDirection,
                       const TravelLimits* limits, int acceleration)
{
    if (ready_ || !GPIO_IS_VALID_OUTPUT_GPIO(stepPin) ||
        !GPIO_IS_VALID_OUTPUT_GPIO(dirPin) || stepPin == dirPin || acceleration <= 0) {
        return false;
    }

    stepPin_ = stepPin;
    dirPin_ = dirPin;
    invertDirection_ = invertDirection;

    if (gpio_set_level(stepPin_, 0) != ESP_OK ||
        gpio_set_level(dirPin_, invertDirection_ ? 1 : 0) != ESP_OK) return false;

    gpio_config_t config = {};
    config.pin_bit_mask = (1ULL << stepPin_) | (1ULL << dirPin_);
    config.mode = GPIO_MODE_OUTPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;

    if (gpio_config(&config) != ESP_OK) return false;

    if (limits) {
        if (!GPIO_IS_VALID_GPIO(limits->lowerSwitch) || limits->lowerSwitch == stepPin ||
            limits->lowerSwitch == dirPin || limits->maxSteps <= 0 ||
            limits->homingSpeed <= 0 || limits->homingSpeed > MAX_SPEED) return false;

        config.pin_bit_mask = 1ULL << limits->lowerSwitch;
        config.mode = GPIO_MODE_INPUT;
        if (gpio_config(&config) != ESP_OK) return false;
    }
    limits_ = limits ? *limits : TravelLimits{};
    travel_ = Travel::SEEK;
    position_ = 0;
    stepsLeft_ = 0;
    movePulseCount_ = 0;
    moveCompleted_ = false;
    nextStep_ = 0;
    acceleration_ = acceleration;
    blockedSign_ = requestSign_ = 0;
    blocked_ = Block::NONE;
    contactLatched_ = false;
    switchHigh_ = limits && gpio_get_level(limits->lowerSwitch);
    switchChangedUs_ = esp_timer_get_time();

    gptimer_config_t timerConfig = {};
    timerConfig.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    timerConfig.direction = GPTIMER_COUNT_UP;
    timerConfig.resolution_hz = TIMER_HZ;
    if (gptimer_new_timer(&timerConfig, &timer_) != ESP_OK) return false;

    gptimer_event_callbacks_t callbacks = {};
    callbacks.on_alarm = &SimpleNEMA::onAlarm;
    if (gptimer_register_event_callbacks(timer_, &callbacks, this) != ESP_OK ||
        !armAlarm(CHECK_US) || gptimer_enable(timer_) != ESP_OK) {
        gptimer_del_timer(timer_);
        timer_ = nullptr;
        return false;
    }
    if (gptimer_start(timer_) != ESP_OK) {
        gptimer_disable(timer_);
        gptimer_del_timer(timer_);
        timer_ = nullptr;
        return false;
    }

    ready_ = true;
    return true;
}

void SimpleNEMA::setSpeed(int stepsPerSecond) { setSpeed(stepsPerSecond, 0); }

void SimpleNEMA::setSpeed(int stepsPerSecond, int64_t deadlineUs)
{
    if (!ready_) return;

    if (stepsPerSecond > MAX_SPEED) stepsPerSecond = MAX_SPEED;
    if (stepsPerSecond < -MAX_SPEED) stepsPerSecond = -MAX_SPEED;

    portENTER_CRITICAL(&lock_);
    if (stepsPerSecond && stepsLeft_) {
        portEXIT_CRITICAL(&lock_);
        return;
    }
    if (!stepsPerSecond) stepsLeft_ = 0;
    if (limits_.lowerSwitch != GPIO_NUM_NC) {
        const int sign = (stepsPerSecond > 0) - (stepsPerSecond < 0);
        if (sign != requestSign_ && travel_ != Travel::FAULT) blocked_ = Block::NONE;
        requestSign_ = sign;
        if (sign && sign == blockedSign_) {
            portEXIT_CRITICAL(&lock_);
            return;
        }
        blockedSign_ = 0;
    }

    if (stepsPerSecond != 0 && travel_ == Travel::FAULT) {
        portEXIT_CRITICAL(&lock_);
        return;
    }
    if (stepsPerSecond == 0 || (speed_ > 0 && stepsPerSecond < 0) ||
        (speed_ < 0 && stepsPerSecond > 0) ||
        (deadlineUs_ && esp_timer_get_time() >= deadlineUs_)) {
        nextStep_ = 0;
    }
    speed_ = stepsPerSecond;
    if (stepsPerSecond) moveCompleted_ = false;
    deadlineUs_ = stepsPerSecond != 0 ? deadlineUs : 0;
    if (stepsPerSecond == 0) gpio_set_level(stepPin_, 0);
    portEXIT_CRITICAL(&lock_);
}

bool SimpleNEMA::moveSteps(uint32_t pulses, int stepsPerSecond, int64_t deadlineUs)
{
    if (!ready_ || !pulses || !stepsPerSecond ||
        stepsPerSecond < -MAX_SPEED || stepsPerSecond > MAX_SPEED) return false;

    const int sign = stepsPerSecond > 0 ? 1 : -1;
    portENTER_CRITICAL(&lock_);
    const bool limited = limits_.lowerSwitch != GPIO_NUM_NC;
    const bool accepted = !speed_ && travel_ != Travel::FAULT && deadlineUs > esp_timer_get_time() &&
                          (!limited || (travel_ == Travel::READY && sign != blockedSign_));
    if (accepted) {
        if (limited) {
            requestSign_ = sign;
            blockedSign_ = 0;
            blocked_ = Block::NONE;
        }
        stepsLeft_ = pulses;
        movePulseCount_ = 0;
        moveCompleted_ = false;
        nextStep_ = 0;
        deadlineUs_ = deadlineUs;
        speed_ = stepsPerSecond;
    }
    portEXIT_CRITICAL(&lock_);
    return accepted;
}

bool SimpleNEMA::refreshMoveDeadline(int64_t deadlineUs)
{
    portENTER_CRITICAL(&lock_);
    const int64_t now = esp_timer_get_time();
    const bool active = stepsLeft_ && now < deadlineUs_ && now < deadlineUs;
    if (active) {
        deadlineUs_ = deadlineUs;
    } else if (stepsLeft_) {
        stepsLeft_ = 0;
        speed_ = requestSign_ = 0;
        deadlineUs_ = nextStep_ = 0;
    }
    portEXIT_CRITICAL(&lock_);
    return active;
}

bool SimpleNEMA::moveCompleted() const
{
    portENTER_CRITICAL(&lock_);
    const bool complete = moveCompleted_ && travel_ != Travel::FAULT;
    portEXIT_CRITICAL(&lock_);
    return complete;
}

uint32_t SimpleNEMA::movePulseCount() const
{
    portENTER_CRITICAL(&lock_);
    const uint32_t count = movePulseCount_;
    portEXIT_CRITICAL(&lock_);
    return count;
}

void SimpleNEMA::stop()
{
    setSpeed(0);
}

bool SimpleNEMA::isMoving() const
{
    portENTER_CRITICAL(&lock_);
    bool moving = speed_ != 0;
    portEXIT_CRITICAL(&lock_);
    return moving;
}

SimpleNEMA::TravelStatus SimpleNEMA::travelStatus() const
{
    portENTER_CRITICAL(&lock_);
    const int request = requestSign_ ? (goingUp(requestSign_) ? 1 : -1) : 0;
    const TravelStatus result{position_, travel_ == Travel::READY,
                              travel_ == Travel::FAULT, switchHigh_, speed_ != 0 && blocked_ == Block::NONE,
                              request, dirHigh(requestSign_), travel_, blocked_,
                              contactLatched_ && switchHigh_ && travel_ == Travel::READY && position_ == 0};
    portEXIT_CRITICAL(&lock_);
    return result;
}

void SimpleNEMA::inhibitTravelMotion(Block reason)
{
    blocked_ = reason;
    stepsLeft_ = 0;
    if (!speed_) return;
    blockedSign_ = speed_ > 0 ? 1 : -1;
    speed_ = 0;
    nextStep_ = 0;
    deadlineUs_ = 0;
}

void SimpleNEMA::checkTravel(int64_t nowUs, bool high)
{
    if (high != switchHigh_) {
        switchHigh_ = high;
        switchChangedUs_ = nowUs;
    }
    if (travel_ == Travel::FAULT) return;

    // GPIO crudo. La parada de descenso tiene prioridad sobre cualquier estado.
    if (high && requestSign_ && !goingUp(requestSign_))
        inhibitTravelMotion(Block::LOWER_LIMIT);

    if (nowUs - switchChangedUs_ < SWITCH_DEBOUNCE_US || high == contactLatched_) return;
    contactLatched_ = high;
    if (high) {
        // Un circuito NC abierto también se lee HIGH y puede fijar un cero incorrecto.
        position_ = 0;
        travel_ = Travel::READY;
    }
}

SimpleNEMA::Block SimpleNEMA::travelBlock(int64_t nowUs) const
{
    const bool up = goingUp(speed_);
    if (travel_ == Travel::FAULT) return blocked_;
    if (up) {
        if (switchHigh_ && !contactLatched_) return Block::SWITCH_SETTLING;
        if (travel_ != Travel::READY) return Block::NOT_HOMED;
        if (position_ >= limits_.maxSteps) return Block::UPPER_LIMIT;
    } else {
        if (switchHigh_) return Block::LOWER_LIMIT;
        if (travel_ == Travel::SEEK && !deadlineUs_) return Block::NOT_HOMED;
        if (nowUs - switchChangedUs_ < SWITCH_DEBOUNCE_US) return Block::SWITCH_SETTLING;
    }
    return Block::NONE;
}

bool SimpleNEMA::armAlarm(uint64_t count)
{
    gptimer_alarm_config_t alarm = {};
    alarm.alarm_count = count;
    return gptimer_set_alarm_action(timer_, &alarm) == ESP_OK;
}

bool SimpleNEMA::onAlarm(gptimer_handle_t, const gptimer_alarm_event_data_t*, void* arg)
{
    auto* motor = static_cast<SimpleNEMA*>(arg);
    portENTER_CRITICAL_ISR(&motor->lock_);
    motor->tick();

    uint64_t count = 0;
    bool scheduled = gptimer_get_raw_count(motor->timer_, &count) == ESP_OK;
    if (scheduled) {
        uint64_t wake = count + CHECK_US;
        if (motor->nextStep_ && motor->nextStep_ < wake) wake = motor->nextStep_;
        if (motor->deadlineUs_) {
            const int64_t remaining = motor->deadlineUs_ - esp_timer_get_time();
            const uint64_t expiry = count + (remaining > 0 ? remaining : 0);
            if (expiry < wake) wake = expiry;
        }
        // Dar tiempo al driver para armar la alarma antes de alcanzar el valor.
        if (wake < count + MIN_ALARM_US) wake = count + MIN_ALARM_US;
        scheduled = motor->armAlarm(wake);
    }
    if (!scheduled) {
        motor->travel_ = Travel::FAULT;
        motor->inhibitTravelMotion(Block::TIMER_FAULT);
    }
    portEXIT_CRITICAL_ISR(&motor->lock_);
    return false;
}

int SimpleNEMA::motionRate(int64_t nowUs)
{
    if (deadlineUs_ && nowUs >= deadlineUs_) {
        stepsLeft_ = 0;
        speed_ = 0;
        deadlineUs_ = 0;
        requestSign_ = 0;
        blocked_ = Block::NONE;
    }

    if (limits_.lowerSwitch != GPIO_NUM_NC) {
        checkTravel(nowUs, gpio_get_level(limits_.lowerSwitch));
        if (speed_) {
            blocked_ = travelBlock(nowUs);
            if (blocked_ != Block::NONE) {
                if (blocked_ != Block::SWITCH_SETTLING) inhibitTravelMotion(blocked_);
                return 0;
            }
        }
    }
    const int target = speed_ > 0 ? speed_ : -speed_;
    if (limits_.lowerSwitch != GPIO_NUM_NC && travel_ == Travel::SEEK &&
        target > limits_.homingSpeed) return limits_.homingSpeed;
    return target;
}

void SimpleNEMA::planStep(uint64_t phase, uint64_t count)
{
    const int rate = rateMilli_ / 1000;
    if (periodRate_ != rate) {
        periodRate_ = rate;
        periodRemainder_ = 0;
    }
    int interval = TIMER_HZ / rate;
    periodRemainder_ += TIMER_HZ - interval * rate;
    if (periodRemainder_ >= rate) {
        ++interval;
        periodRemainder_ -= rate;
    }

    nextStep_ = phase + interval;
    // Si la ISR llega tarde, omitir el atraso en vez de acortar el próximo intervalo.
    if (nextStep_ <= count + interval / 2) nextStep_ = count + interval;
}

void SimpleNEMA::tick()
{
    int target = motionRate(esp_timer_get_time());
    if (!target) {
        nextStep_ = 0;
        return;
    }

    uint64_t count = 0;
    if (gptimer_get_raw_count(timer_, &count) != ESP_OK) {
        travel_ = Travel::FAULT;
        inhibitTravelMotion(Block::TIMER_FAULT);
        return;
    }

    if (!nextStep_) {
        if (gpio_set_level(dirPin_, dirHigh(speed_)) != ESP_OK) {
            travel_ = Travel::FAULT;
            inhibitTravelMotion(Block::GPIO_FAULT);
            return;
        }
        // El primer período a baja velocidad también da margen de establecimiento a DIR.
        rateMilli_ = (uint32_t(target) < START_RATE ? uint32_t(target) : START_RATE) * 1000;
        accelerationRemainder_ = 0;
        periodRate_ = 0;
        planStep(count, count);
        return;
    }
    if (count < nextStep_) return;

    // Releer la entrada y la caducidad con DIR ya fijado, justo antes del flanco.
    target = motionRate(esp_timer_get_time());
    if (!target) {
        nextStep_ = 0;
        return;
    }
    if (gpio_set_level(stepPin_, 1) != ESP_OK) {
        travel_ = Travel::FAULT;
        inhibitTravelMotion(Block::GPIO_FAULT);
        return;
    }
    if (stepsLeft_) ++movePulseCount_;
    // El pulso de 10 µs queda serializado con STOP mediante el mismo bloqueo.
    esp_rom_delay_us(PULSE_US);
    const bool lowered = gpio_set_level(stepPin_, 0) == ESP_OK;

    if (limits_.lowerSwitch != GPIO_NUM_NC) position_ += goingUp(speed_) ? 1 : -1;
    if (!lowered) {
        travel_ = Travel::FAULT;
        inhibitTravelMotion(Block::GPIO_FAULT);
        return;
    }
    if (stepsLeft_ && --stepsLeft_ == 0) {
        moveCompleted_ = true;
        speed_ = requestSign_ = 0;
        deadlineUs_ = nextStep_ = 0;
        return;
    }
    if (limits_.lowerSwitch != GPIO_NUM_NC && goingUp(speed_) && position_ >= limits_.maxSteps) {
        inhibitTravelMotion(Block::UPPER_LIMIT);
        return;
    }

    const uint32_t ceiling = target * 1000;
    if (rateMilli_ < ceiling) {
        // Incremento a × período nominal, conservando la fracción de la rampa.
        const uint64_t delta = uint64_t(acceleration_) * (TIMER_HZ / periodRate_) + accelerationRemainder_;
        const uint64_t rate = rateMilli_ + delta / 1000;
        rateMilli_ = rate < ceiling ? uint32_t(rate) : ceiling;
        accelerationRemainder_ = delta % 1000;
    } else {
        rateMilli_ = ceiling;
        accelerationRemainder_ = 0;
    }
    planStep(nextStep_, count);
}

void SimpleNEMA::end()
{
    if (!ready_) return;

    stop();
    gptimer_stop(timer_);
    gptimer_disable(timer_);
    gptimer_del_timer(timer_);
    timer_ = nullptr;
    gpio_set_level(stepPin_, 0);
    ready_ = false;
}
