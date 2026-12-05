#pragma once

#include <cstdint>
#include "driver/i2c.h"
#include "esp_err.h"

class SimpleLCD_I2C {
public:
    bool setup(i2c_port_t port = I2C_NUM_0,
               gpio_num_t sda = GPIO_NUM_21,
               gpio_num_t scl = GPIO_NUM_22,
               uint8_t address = 0x27);

    void clear();
    void home();
    void setCursor(uint8_t column, uint8_t row);
    void print(const char* text);
    void printLine(uint8_t row, const char* text);
    void backlight(bool on);
    void end();

    bool ready() const { return ready_; }
    esp_err_t lastError() const { return lastError_; }

private:
    i2c_port_t port_ = I2C_NUM_0;
    uint8_t address_ = 0x27;
    uint8_t light_ = 0x08;
    bool ready_ = false;
    bool driverInstalled_ = false;
    esp_err_t lastError_ = ESP_OK;

    bool writeByte(uint8_t value);
    bool writeNibble(uint8_t nibble, uint8_t control);
    bool send(uint8_t value, bool data);
    bool command(uint8_t value);
    void delayUs(uint32_t microseconds);
};
