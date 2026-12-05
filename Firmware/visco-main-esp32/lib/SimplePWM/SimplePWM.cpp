
#include "SimplePWM.h"

SimplePWM::SimplePWM()
{
}

bool SimplePWM::setup(
    int gpio_num,
    uint8_t channel,
    unsigned int invert,
    uint8_t bit_resolution,
    uint32_t frequency,
    ledc_timer_t timer,
    ledc_mode_t mode,
    ledc_intr_type_t interrupt, bool configureTimer)
{
    ready_ = false;
    if (!bit_resolution || bit_resolution > 20 || !frequency) return false;
    _channel = (ledc_channel_t)channel;
    _timer = timer;
    _mode = mode;
    // At 8 bits LEDC has 256 ticks per period; 256 is steady HIGH.
    // ESP32 cannot encode steady HIGH at its hardware maximum 20-bit resolution.
    _max_digital_level = (1UL << bit_resolution) - (bit_resolution == 20 ? 1u : 0u);

    // ================= TIMER =================

    ledc_timer_config_t ledc_timer = {};

    ledc_timer.speed_mode = _mode;
    ledc_timer.duty_resolution = (ledc_timer_bit_t)bit_resolution;
    ledc_timer.timer_num = _timer;
    ledc_timer.freq_hz = frequency;
    ledc_timer.clk_cfg = LEDC_AUTO_CLK;

    if (configureTimer && ledc_timer_config(&ledc_timer) != ESP_OK) return false;
    if (ledc_get_freq(_mode, _timer) != frequency) return false;

    // ================= CHANNEL =================

    ledc_channel_config_t ledc_channel = {};

    ledc_channel.gpio_num = gpio_num;
    ledc_channel.speed_mode = _mode;
    ledc_channel.channel = _channel;
    ledc_channel.intr_type = interrupt;
    ledc_channel.timer_sel = _timer;
    ledc_channel.duty = 0;
    ledc_channel.hpoint = 0;
    ledc_channel.sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD;
    ledc_channel.flags.output_invert = invert ? 1 : 0;

    ready_ = ledc_channel_config(&ledc_channel) == ESP_OK;
    return ready_;
}

bool SimplePWM::setDigitalLevel(
    uint32_t digital_level,
    uint32_t hpoint)
{
    if (digital_level > _max_digital_level)
    {
        digital_level = _max_digital_level;
    }

    // One foreground owner per channel; no fade interrupt or blocking fade wait.
    return ready_ && ledc_set_duty_with_hpoint(_mode, _channel, digital_level, hpoint) == ESP_OK &&
           ledc_update_duty(_mode, _channel) == ESP_OK;
}

bool SimplePWM::setDuty(float duty_percentage)
{
    if (duty_percentage < 0.0f)
        duty_percentage = 0.0f;

    if (duty_percentage > 100.0f)
        duty_percentage = 100.0f;

    uint32_t digital_level =
        (uint32_t)(
            duty_percentage * _max_digital_level / 100.0f
        );

    return setDigitalLevel(digital_level, 0);
}

bool SimplePWM::matches(uint32_t level) const
{
    return ready_ && ledc_get_duty(_mode, _channel) == level;
}

bool SimplePWM::stopLow()
{
    if (!ready_) return true;
    if (ledc_stop(_mode, _channel, 0) != ESP_OK) return false;
    ready_ = false;
    return true;
}

void SimplePWM::setFrequency(uint32_t frequency)
{
    ledc_set_freq(_mode, _timer, frequency);
}

float SimplePWM::getDuty()
{
    return 100.0f *
        ledc_get_duty(_mode, _channel) /
        (float)_max_digital_level;
}

uint32_t SimplePWM::getFrequency()
{
    return ledc_get_freq(_mode, _timer);
}
