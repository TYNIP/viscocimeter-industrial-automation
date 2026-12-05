#include "SimpleBuzzer.h"

#include "driver/ledc.h"
#include "esp_timer.h"

namespace {
// Milisegundos alternados ON/OFF. Las celdas sin duración quedan en cero.
constexpr uint8_t MAX_STEPS = 5;
constexpr uint16_t patterns[][MAX_STEPS] = {
    { 50},                     // CLICK
    {100, 100, 100},           // SUCCESS
    {150, 100, 150, 100, 150}, // WARNING
    {400, 200, 400},           // ERROR
    {300, 100, 100},           // START
    {100, 100, 200, 100, 400}, // FINISH
    {700},                     // STOP
    {300, 300}                 // ALARM
};

struct Note { uint16_t hz, ms; };
// Original motifs. Zero frequency is a rest.
constexpr Note air[] = {{587,120},{0,60},{880,120},{587,120},{0,60},{1047,240},{0,240}};
constexpr Note liquid[] = {{784,180},{988,140},{1175,180},{1047,140},{880,260},{0,180}};
constexpr Note measure[] = {{1568,100},{0,100},{1568,100},{0,180},{1319,240},{1760,140},{0,340}};

constexpr Note water[] = {{660,140},{0,100},{880,140},{0,620}};

template<unsigned N>
uint16_t noteAt(const Note (&notes)[N], uint32_t elapsed)
{
    uint32_t period = 0;
    for (const auto& note : notes) period += note.ms;
    elapsed %= period;
    for (const auto& note : notes) {
        if (elapsed < note.ms) return note.hz;
        elapsed -= note.ms;
    }
    return 0;
}

constexpr auto PWM_MODE = LEDC_LOW_SPEED_MODE;
constexpr auto PWM_TIMER = LEDC_TIMER_0;
constexpr auto PWM_CHANNEL = LEDC_CHANNEL_0;
constexpr uint32_t PWM_HZ = 2000;
constexpr uint32_t PWM_DUTY = 80; // Ciclo útil a 8 bits: PWM_DUTY / 256.
}

bool SimpleBuzzer::setup(int pin, Type type, bool activeHigh)
{
    if (ready_ || !GPIO_IS_VALID_OUTPUT_GPIO(pin) || (type != ACTIVE && type != PASSIVE))
        return false;

    if (type == ACTIVE) {
        // Preparar el nivel de reposo antes de habilitar la salida, incluso con polaridad LOW.
        if (!gpio_.setup(pin, GPI, activeHigh ? GPIO_PULLDOWN_ONLY : GPIO_PULLUP_ONLY) ||
            !gpio_.set(!activeHigh) ||
            gpio_set_direction(static_cast<gpio_num_t>(pin), GPO) != ESP_OK)
            return false;
    } else {
        ledc_timer_config_t timer = {};
        timer.speed_mode = PWM_MODE;
        timer.timer_num = PWM_TIMER;
        timer.duty_resolution = LEDC_TIMER_8_BIT;
        timer.freq_hz = PWM_HZ;
        timer.clk_cfg = LEDC_AUTO_CLK;
        if (ledc_timer_config(&timer) != ESP_OK) return false;

        ledc_channel_config_t channel = {};
        channel.gpio_num = pin;
        channel.speed_mode = PWM_MODE;
        channel.channel = PWM_CHANNEL;
        channel.timer_sel = PWM_TIMER;
        channel.flags.output_invert = !activeHigh;
        if (ledc_channel_config(&channel) != ESP_OK) return false;
    }

    type_ = type;
    activeHigh_ = activeHigh;
    ready_ = true;
    return true;
}

bool SimpleBuzzer::safetyTone() const
{
    return pattern_ == patterns[STOP] || pattern_ == patterns[ALARM];
}

void SimpleBuzzer::setOutput(bool enabled, uint16_t frequency)
{
    if (type_ == ACTIVE) {
        gpio_.set(enabled == activeHigh_);
    } else if (enabled) {
        if (frequency != pwmHz_) {
            if (ledc_set_freq(PWM_MODE, PWM_TIMER, frequency) != ESP_OK) {
                ledc_stop(PWM_MODE, PWM_CHANNEL, 0);
                return;
            }
            pwmHz_ = frequency;
        }
        ledc_set_duty(PWM_MODE, PWM_CHANNEL, PWM_DUTY);
        ledc_update_duty(PWM_MODE, PWM_CHANNEL);
    } else {
        ledc_stop(PWM_MODE, PWM_CHANNEL, 0);
    }
}

void SimpleBuzzer::on()
{
    if (!ready_ || procedure_ != SILENT || safetyTone()) return;
    pattern_ = nullptr;
    deadlineUs_ = 0;
    playing_ = true;
    setOutput(true);
}

void SimpleBuzzer::off()
{
    if (!ready_) return;
    if (procedure_ != SILENT) silenced_ = procedure_;
    procedure_ = SILENT;
    playing_ = false;
    pattern_ = nullptr;
    deadlineUs_ = 0;
    setOutput(false);
}

void SimpleBuzzer::beep(uint32_t durationMs)
{
    if (!ready_ || procedure_ != SILENT || safetyTone()) return;
    if (!durationMs) { off(); return; }
    on();
    deadlineUs_ = esp_timer_get_time() + int64_t(durationMs) * 1000;
}

void SimpleBuzzer::play(Tone tone)
{
    if (!ready_ || tone < CLICK || tone > ALARM) return;
    if (tone != STOP && tone != ALARM && (procedure_ != SILENT || safetyTone())) return;
    if (procedure_ != SILENT) silenced_ = procedure_;
    procedure_ = SILENT;
    pattern_ = patterns[tone];
    step_ = 0;
    repeat_ = tone == ALARM;
    playing_ = true;
    setOutput(true);
    deadlineUs_ = esp_timer_get_time() + int64_t(pattern_[0]) * 1000;
}

void SimpleBuzzer::stop() { off(); }

void SimpleBuzzer::update(Procedure acquisition, uint32_t elapsedMs)
{
    if (!ready_) return;
    if (acquisition != silenced_) silenced_ = SILENT;
    if (acquisition != SILENT && acquisition != silenced_ && !safetyTone()) {
        const uint16_t hz = acquisition == CAL_AIR ? noteAt(air,elapsedMs) :
                             acquisition == CAL_LIQUID ? noteAt(liquid,elapsedMs) :
                            acquisition == WATER ? noteAt(water,elapsedMs) : noteAt(measure,elapsedMs);
        if (procedure_ != acquisition || hz != noteHz_) setOutput(hz != 0, hz);
        procedure_ = acquisition;
        noteHz_ = hz;
        playing_ = true;
        pattern_ = nullptr;
        deadlineUs_ = 0;
        return;
    }
    if (procedure_ != SILENT) {
        procedure_ = SILENT;
        off();
    }
    if (!deadlineUs_ || esp_timer_get_time() < deadlineUs_) return;
    if (!pattern_) { off(); return; }
    if (++step_ == MAX_STEPS || pattern_[step_] == 0) {
        if (!repeat_) { off(); return; }
        step_ = 0;
    }

    setOutput(step_ % 2 == 0);
    deadlineUs_ = esp_timer_get_time() + int64_t(pattern_[step_]) * 1000;
}

bool SimpleBuzzer::isPlaying() const { return playing_; }
