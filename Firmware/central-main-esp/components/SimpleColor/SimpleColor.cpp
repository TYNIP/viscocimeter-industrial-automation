#include "SimpleColor.h"

namespace {
constexpr int counterLimit = 32767;
constexpr unsigned glitchFilterNs = 1000;
}

COLORSENSOR::~COLORSENSOR()
{
    if (timer) {
        esp_timer_stop(timer);
        esp_timer_delete(timer);
    }
    if (enabled) {
        pcnt_unit_stop(counter);
        pcnt_unit_disable(counter);
    }
    if (channel) pcnt_del_channel(channel);
    if (counter) pcnt_del_unit(counter);
}

bool COLORSENSOR::setup(const uint8_t pins[3], uint32_t window, uint32_t settle, uint32_t late)
{
    if (counter) return false;
    if (!pins || !window || !settle || window > UINT32_MAX / 2 ||
        pins[0] == pins[1] || pins[0] == pins[2] || pins[1] == pins[2] ||
        !GPIO_IS_VALID_OUTPUT_GPIO(pins[0]) || !GPIO_IS_VALID_OUTPUT_GPIO(pins[1]) ||
        !GPIO_IS_VALID_GPIO(pins[2]))
        return check("INVALID_ARGUMENT", ESP_ERR_INVALID_ARG);

    frame = {};
    selectors[0] = static_cast<gpio_num_t>(pins[0]);
    selectors[1] = static_cast<gpio_num_t>(pins[1]);
    sampleUs = window;
    settleUs = settle;
    lateUs = late;

    gpio_config_t gpio{};
    gpio.pin_bit_mask = (1ULL << pins[0]) | (1ULL << pins[1]);
    gpio.mode = GPIO_MODE_OUTPUT;
    if (!check("CONFIG_SELECTORS", gpio_config(&gpio))) return false;
    gpio.pin_bit_mask = 1ULL << pins[2];
    gpio.mode = GPIO_MODE_INPUT;
    if (!check("CONFIG_OUT", gpio_config(&gpio))) return false;

    pcnt_unit_config_t unitConfig{};
    unitConfig.high_limit = counterLimit;
    unitConfig.low_limit = -1;
    unitConfig.flags.accum_count = true;
    pcnt_chan_config_t channelConfig{};
    channelConfig.edge_gpio_num = pins[2];
    channelConfig.level_gpio_num = -1;
    pcnt_glitch_filter_config_t glitchFilter{};
    glitchFilter.max_glitch_ns = glitchFilterNs;
    if (!check("PCNT_UNIT", pcnt_new_unit(&unitConfig, &counter)) ||
        !check("PCNT_CHANNEL", pcnt_new_channel(counter, &channelConfig, &channel)) ||
        !check("PCNT_EDGE", pcnt_channel_set_edge_action(channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                       PCNT_CHANNEL_EDGE_ACTION_HOLD)) ||
        !check("PCNT_OVERFLOW", pcnt_unit_add_watch_point(counter, counterLimit)) ||
        !check("PCNT_GLITCH_FILTER", pcnt_unit_set_glitch_filter(counter, &glitchFilter)) ||
        !check("PCNT_ENABLE", pcnt_unit_enable(counter))) return false;
    enabled = true;

    esp_timer_create_args_t timerConfig{};
    timerConfig.callback = sampleTimer;
    timerConfig.arg = this;
    timerConfig.name = "color_window";
    return check("TIMER_CREATE", esp_timer_create(&timerConfig, &timer)) && switchFilter();
}

bool COLORSENSOR::switchFilter()
{
    windowTargetUs = 0;
    // The counter is stopped while the selected photodiodes settle.
    if (!check("SET_S2", gpio_set_level(selectors[0], filter == 1)) ||
        !check("SET_S3", gpio_set_level(selectors[1], filter != 0))) return false;
    stageStartedAtUs = esp_timer_get_time();
    return check("TIMER_SETTLE", esp_timer_start_once(timer, settleUs));
}

void COLORSENSOR::sampleTimer(void* context)
{
    static_cast<COLORSENSOR*>(context)->sample();
}

void COLORSENSOR::sample()
{
    if (!windowTargetUs) {
        if (esp_timer_get_time() - stageStartedAtUs > int64_t(settleUs) + lateUs) {
            frame.failure = "WINDOW_OVERRUN";
            publish();
            frame = {};
            filter = 0;
            switchFilter();
            return;
        }
        if (!check("PCNT_CLEAR", pcnt_unit_clear_count(counter)) ||
            !check("PCNT_START", pcnt_unit_start(counter))) return;
        stageStartedAtUs = esp_timer_get_time();
        windowTargetUs = sampleUs;
        if (!check("TIMER_WINDOW", esp_timer_start_once(timer, sampleUs))) pcnt_unit_stop(counter);
        return;
    }

    // A dark channel may see fewer than two edges in 20 ms. Extend once.
    if (windowTargetUs == sampleUs && esp_timer_get_time() - stageStartedAtUs <= int64_t(sampleUs) + lateUs) {
        int edges = 0;
        if (!check("PCNT_COUNT", pcnt_unit_get_count(counter, &edges))) {
            pcnt_unit_stop(counter);
            return;
        }
        if (edges < 2) {
            const auto elapsed = esp_timer_get_time() - stageStartedAtUs;
            windowTargetUs = 2 * sampleUs;
            if (elapsed < windowTargetUs) {
                if (!check("TIMER_EXTEND", esp_timer_start_once(timer, windowTargetUs - elapsed)))
                    pcnt_unit_stop(counter);
                return;
            }
        }
    }

    const auto endedAt = esp_timer_get_time();
    if (!check("PCNT_STOP", pcnt_unit_stop(counter)) ||
        !check("PCNT_COUNT", pcnt_unit_get_count(counter, &frame.pulses[filter]))) return;
    const auto elapsed = endedAt - stageStartedAtUs;
    frame.windowUs[filter] = static_cast<uint32_t>(elapsed);
    if (elapsed > 0) frame.hz[filter] = 1000000.0f * frame.pulses[filter] / elapsed;

    if (elapsed < windowTargetUs || elapsed > int64_t(windowTargetUs) + lateUs)
        frame.failure = "WINDOW_OVERRUN";
    if (frame.pulses[filter] >= counterLimit) frame.failure = "COUNTER_OVERFLOW";

    if (frame.failure || filter == 2) {
        // Individual filters may be dark. Reject only a frame with no edges at all.
        if (!frame.failure && !frame.pulses[0] && !frame.pulses[1] && !frame.pulses[2])
            frame.failure = "MISSING_CHANNEL_PULSES";
        publish();
        frame = {};
        filter = 0;
    } else {
        ++filter;
    }
    switchFilter();
}

bool COLORSENSOR::check(const char* operation, esp_err_t result)
{
    if (result == ESP_OK) return true;
    frame.failure = operation;
    frame.error = result;
    publish();
    return false;
}

void COLORSENSOR::publish()
{
    frame.sampledAtUs = esp_timer_get_time();
    portENTER_CRITICAL(&mailboxLock);
    latest = frame;
    pending = true;
    portEXIT_CRITICAL(&mailboxLock);
}

bool COLORSENSOR::read(Acquisition& sample)
{
    portENTER_CRITICAL(&mailboxLock);
    const bool available = pending;
    if (available) sample = latest;
    pending = false;
    portEXIT_CRITICAL(&mailboxLock);
    return available;
}
