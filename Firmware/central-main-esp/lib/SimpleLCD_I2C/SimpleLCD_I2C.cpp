#include "SimpleLCD_I2C.h"

#include <cstring>
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
constexpr uint8_t RS = 0x01;
constexpr uint8_t EN = 0x04;
constexpr uint8_t LIGHT = 0x08;
constexpr uint8_t ROW_OFFSET[2] = {0x00, 0x40};
}

void SimpleLCD_I2C::delayUs(uint32_t us)
{
    if (us >= 2000) {
        const uint32_t tickUs = portTICK_PERIOD_MS * 1000;
        // El primer tick puede estar a punto de terminar.
        vTaskDelay((us + tickUs - 1) / tickUs + 1);
    } else {
        esp_rom_delay_us(us);
    }
}

bool SimpleLCD_I2C::writeByte(uint8_t value)
{
    lastError_ = i2c_master_write_to_device(
        port_, address_, &value, 1, pdMS_TO_TICKS(20));
    return lastError_ == ESP_OK;
}

bool SimpleLCD_I2C::writeNibble(uint8_t nibble, uint8_t control)
{
    const uint8_t value = (nibble & 0xF0) | control | light_;
    if (!writeByte(value)) return false;
    if (!writeByte(value | EN)) return false;
    delayUs(2);
    if (!writeByte(value)) return false;
    delayUs(50);
    return true;
}

bool SimpleLCD_I2C::send(uint8_t value, bool data)
{
    uint8_t control = data ? RS : 0;
    return writeNibble(value & 0xF0, control) &&
           writeNibble(static_cast<uint8_t>(value << 4), control);
}

bool SimpleLCD_I2C::command(uint8_t value)
{
    if (!send(value, false)) return false;
    if (value == 0x01 || value == 0x02) delayUs(2000);
    return true;
}

bool SimpleLCD_I2C::setup(i2c_port_t port, gpio_num_t sda,
                          gpio_num_t scl, uint8_t address)
{
    if (ready_ || driverInstalled_) return false;
    if (address < 0x08 || address > 0x77 ||
        !GPIO_IS_VALID_GPIO(sda) || !GPIO_IS_VALID_GPIO(scl) ||
        sda == scl) return false;

    port_ = port;
    address_ = address;
    light_ = LIGHT;

    i2c_config_t config = {};
    config.mode = I2C_MODE_MASTER;
    config.sda_io_num = sda;
    config.scl_io_num = scl;
    config.sda_pullup_en = GPIO_PULLUP_ENABLE;
    config.scl_pullup_en = GPIO_PULLUP_ENABLE;
    config.master.clk_speed = 100000;

    lastError_ = i2c_param_config(port_, &config);
    if (lastError_ != ESP_OK) return false;

    lastError_ = i2c_driver_install(port_, I2C_MODE_MASTER, 0, 0, 0);
    if (lastError_ != ESP_OK) return false;
    driverInstalled_ = true;

    delayUs(50000);
    // Secuencia de arranque HD44780 en modo 4 bits.
    if (!writeNibble(0x30, 0)) { end(); return false; }
    delayUs(5000);
    if (!writeNibble(0x30, 0)) { end(); return false; }
    delayUs(200);
    if (!writeNibble(0x30, 0)) { end(); return false; }
    if (!writeNibble(0x20, 0)) { end(); return false; }

    if (!command(0x28) ||  // 4 bits, 2 lineas, 5x8
        !command(0x08) ||  // display off
        !command(0x01) ||  // clear
        !command(0x06) ||  // cursor avanza
        !command(0x0C)) {  // display on, cursor oculto
        end();
        return false;
    }

    ready_ = true;
    return true;
}

void SimpleLCD_I2C::clear()
{
    if (ready_) command(0x01);
}

void SimpleLCD_I2C::home()
{
    if (ready_) command(0x02);
}

void SimpleLCD_I2C::setCursor(uint8_t column, uint8_t row)
{
    if (!ready_ || row >= 2 || column >= 16) return;
    command(0x80 | (ROW_OFFSET[row] + column));
}

void SimpleLCD_I2C::print(const char* text)
{
    if (!ready_ || !text) return;
    while (*text) {
        if (!send(static_cast<uint8_t>(*text++), true)) return;
    }
}

void SimpleLCD_I2C::printLine(uint8_t row, const char* text)
{
    if (!ready_ || row >= 2) return;
    if (!command(0x80 | ROW_OFFSET[row])) return;
    // Sobrescribe las 16 posiciones para borrar texto anterior.
    bool finished = (text == nullptr);
    for (uint8_t col = 0; col < 16; ++col) {
        char ch = ' ';
        if (!finished) {
            if (text[col] == '\0') finished = true;
            else ch = text[col];
        }
        if (!send(static_cast<uint8_t>(ch), true)) return;
    }
}

void SimpleLCD_I2C::backlight(bool on)
{
    light_ = on ? LIGHT : 0;
    if (driverInstalled_) writeByte(light_);
}

void SimpleLCD_I2C::end()
{
    ready_ = false;
    if (driverInstalled_) {
        i2c_driver_delete(port_);
        driverInstalled_ = false;
    }
}
