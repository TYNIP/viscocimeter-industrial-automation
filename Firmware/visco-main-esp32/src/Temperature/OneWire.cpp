#include "OneWire.h"
#include "../config/TemperatureConfig.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"

namespace oneWire {
static constexpr auto pin = static_cast<gpio_num_t>(thermal::gpio);
static portMUX_TYPE timing = portMUX_INITIALIZER_UNLOCKED;

bool setup() {
    gpio_config_t cfg{};
    cfg.pin_bit_mask = 1ULL << pin;
    cfg.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    cfg.pull_up_en = GPIO_PULLUP_ENABLE; // Bias on release; the external pull-up is still required.
    return gpio_set_level(pin, 1) == ESP_OK && gpio_config(&cfg) == ESP_OK;
}

Presence reset() {
    if (!gpio_get_level(pin)) return Presence::BusLow;
    gpio_set_level(pin, 0);
    esp_rom_delay_us(480);
    portENTER_CRITICAL(&timing);
    gpio_set_level(pin, 1);
    esp_rom_delay_us(70);
    const bool present = !gpio_get_level(pin);
    portEXIT_CRITICAL(&timing);
    esp_rom_delay_us(410);
    if (!gpio_get_level(pin)) return Presence::BusLow;
    return present ? Presence::Present : Presence::Absent;
}

bool readBit() {
    portENTER_CRITICAL(&timing);
    gpio_set_level(pin, 0);
    esp_rom_delay_us(3);
    gpio_set_level(pin, 1);
    esp_rom_delay_us(9);
    const bool bit = gpio_get_level(pin);
    portEXIT_CRITICAL(&timing);
    esp_rom_delay_us(55);
    return bit;
}

uint8_t readByte() {
    uint8_t value = 0;
    for (unsigned i = 0; i < 8; ++i)
        if (readBit()) value |= 1u << i;
    return value;
}

void writeByte(uint8_t value) {
    for (unsigned i = 0; i < 8; ++i, value >>= 1) {
        const bool one = value & 1;
        portENTER_CRITICAL(&timing);
        gpio_set_level(pin, 0);
        esp_rom_delay_us(one ? 6 : 60);
        gpio_set_level(pin, 1); // Open drain: release DQ.
        portEXIT_CRITICAL(&timing);
        esp_rom_delay_us(one ? 64 : 10);
    }
}
}
