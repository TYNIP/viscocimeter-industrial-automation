#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

class COLORSENSOR
{
public:
    COLORSENSOR() = default;
    ~COLORSENSOR();
    COLORSENSOR(const COLORSENSOR&) = delete;
    COLORSENSOR& operator=(const COLORSENSOR&) = delete;

    struct Acquisition {
        float hz[3] = {};
        int pulses[3] = {};
        uint32_t windowUs[3] = {};
        int64_t sampledAtUs = 0;
        const char* failure = nullptr;
        esp_err_t error = ESP_OK;
    };

    bool setup(const uint8_t pins[3], uint32_t sampleUs, uint32_t settleUs, uint32_t lateUs);
    bool read(Acquisition& sample);

private:
    static void sampleTimer(void* context);
    void sample();
    bool switchFilter();
    bool check(const char* operation, esp_err_t result);
    void publish();

    pcnt_unit_handle_t counter = nullptr;
    pcnt_channel_handle_t channel = nullptr;
    esp_timer_handle_t timer = nullptr;
    gpio_num_t selectors[2] = {GPIO_NUM_NC, GPIO_NUM_NC};
    bool enabled = false;
    int filter = 0;
    uint32_t sampleUs = 0, settleUs = 0, lateUs = 0;
    uint32_t windowTargetUs = 0;
    int64_t stageStartedAtUs = 0;
    Acquisition frame;

    portMUX_TYPE mailboxLock = portMUX_INITIALIZER_UNLOCKED;
    Acquisition latest;
    bool pending = false;
};
