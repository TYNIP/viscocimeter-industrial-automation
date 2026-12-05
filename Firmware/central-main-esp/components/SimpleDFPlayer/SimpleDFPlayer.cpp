#include "SimpleDFPlayer.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace {
constexpr auto PORT = UART_NUM_1;
constexpr int BAUD_RATE = 9600;
constexpr int FRAME_SIZE = 10;
constexpr int64_t FRAME_WIRE_US = (FRAME_SIZE * 10 * 1000000 + BAUD_RATE - 1) / BAUD_RATE; // 8N1.
constexpr int64_t STARTUP_US = 5000000;
constexpr int64_t SD_SETTLE_US = 500000;
constexpr int64_t COMMAND_INTERVAL_US = 100000;
constexpr uint8_t CMD_SELECT_DEVICE = 0x09, CMD_VOLUME = 0x06, CMD_PLAY = 0x12;
constexpr uint16_t SD_DEVICE = 0x0002;
constexpr uint8_t INITIAL_VOLUME = 18;
constexpr const char* TAG = "DFPlayer";

esp_err_t isolateTx(int pin)
{
    // Alta impedancia, sin pull interno. En Rev D el buffer U204 aísla el dominio apagado.
    gpio_config_t config = {};
    config.pin_bit_mask = 1ULL << pin;
    config.mode = GPIO_MODE_INPUT;
    return gpio_config(&config);
}
}

bool SimpleDFPlayer::setup(int txPin, int powerPin)
{
    if (powerPin_ != -1 || txPin == powerPin || !GPIO_IS_VALID_OUTPUT_GPIO(txPin) ||
        !GPIO_IS_VALID_OUTPUT_GPIO(powerPin) || uart_is_driver_installed(PORT)) {
        ESP_LOGE(TAG, "Setup rejected: unavailable UART1 or GPIO (TX%d POWER%d)", txPin, powerPin);
        return false;
    }

    if (isolateTx(txPin) != ESP_OK ||
        gpio_set_level(static_cast<gpio_num_t>(powerPin), 0) != ESP_OK) {
        ESP_LOGE(TAG, "Could not isolate TX%d or preload POWER%d LOW", txPin, powerPin);
        return false;
    }

    gpio_config_t power = {};
    power.pin_bit_mask = 1ULL << powerPin;
    power.mode = GPIO_MODE_OUTPUT;
    power.pull_down_en = GPIO_PULLDOWN_ENABLE;
    if (gpio_config(&power) != ESP_OK) {
        ESP_LOGE(TAG, "Could not configure POWER%d", powerPin);
        return false;
    }

    uart_config_t uart = {};
    uart.baud_rate = BAUD_RATE;
    uart.data_bits = UART_DATA_8_BITS;
    uart.parity = UART_PARITY_DISABLE;
    uart.stop_bits = UART_STOP_BITS_1;
    uart.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart.source_clk = UART_SCLK_DEFAULT;
    // ESP-IDF exige buffer RX aunque no se enrute ningún pin de entrada.
    if (uart_param_config(PORT, &uart) != ESP_OK ||
        uart_set_line_inverse(PORT, UART_SIGNAL_INV_DISABLE) != ESP_OK ||
        uart_driver_install(PORT, 256, 0, 0, nullptr, 0) != ESP_OK) {
        ESP_LOGE(TAG, "Could not configure or install UART1");
        return false;
    }

    txPin_ = txPin;
    powerPin_ = powerPin;
    ESP_LOGI(TAG, "Setup OK - UART1 TX%d POWER%d", txPin_, powerPin_);
    return true;
}

void SimpleDFPlayer::on()
{
    if (powerPin_ == -1 || state_ != State::OFF) return;
    if (gpio_set_level(static_cast<gpio_num_t>(powerPin_), 1) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo encender el módulo");
        return;
    }
    state_ = State::STARTING;
    txErrorLogged_ = false;
    nextCommandUs_ = esp_timer_get_time() + STARTUP_US;
    ESP_LOGI(TAG, "Power enabled");
}

void SimpleDFPlayer::off()
{
    if (powerPin_ == -1) return;
    state_ = State::OFF;
    if (isolateTx(txPin_) != ESP_OK) ESP_LOGE(TAG, "No se pudo aislar TX");
    if (gpio_set_level(static_cast<gpio_num_t>(powerPin_), 0) != ESP_OK)
        ESP_LOGE(TAG, "No se pudo apagar el módulo");
}

void SimpleDFPlayer::update()
{
    if (esp_timer_get_time() < nextCommandUs_) return;

    switch (state_) {
    case State::STARTING:
        // Conectar TX una sola vez. La UART mantiene el reposo alto hasta off().
        if (uart_set_pin(PORT, txPin_, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
            ESP_LOGE(TAG, "Could not route UART1 to TX%d", txPin_);
            off();
            return;
        }
        ESP_LOGI(TAG, "Startup delay completed");
        state_ = State::SELECT_SD;
        [[fallthrough]];
    case State::SELECT_SD:
        if (writeCommand(CMD_SELECT_DEVICE, SD_DEVICE, SD_SETTLE_US)) state_ = State::SET_VOLUME;
        break;
    case State::SET_VOLUME:
        if (writeCommand(CMD_VOLUME, INITIAL_VOLUME, COMMAND_INTERVAL_US)) state_ = State::WAIT_READY;
        break;
    case State::WAIT_READY:
        state_ = State::READY;
        ESP_LOGI(TAG, "Ready to transmit");
        break;
    case State::OFF:
    case State::READY:
        break;
    }
}

bool SimpleDFPlayer::ready() const { return state_ == State::READY; }

bool SimpleDFPlayer::play(uint16_t track) { return track >= 1 && track <= 9999 && sendCommand(CMD_PLAY, track); }
bool SimpleDFPlayer::pause() { return sendCommand(0x0E); }
bool SimpleDFPlayer::resume() { return sendCommand(0x0D); }
bool SimpleDFPlayer::stop() { return sendCommand(0x16); }
bool SimpleDFPlayer::setVolume(uint8_t volume) { return volume <= 30 && sendCommand(CMD_VOLUME, volume); }
bool SimpleDFPlayer::next() { return sendCommand(0x01); }
bool SimpleDFPlayer::previous() { return sendCommand(0x02); }

bool SimpleDFPlayer::sendCommand(uint8_t command, uint16_t parameter)
{
    return ready() && writeCommand(command, parameter, COMMAND_INTERVAL_US);
}

bool SimpleDFPlayer::writeCommand(uint8_t command, uint16_t parameter, int64_t settleUs)
{
    if (esp_timer_get_time() < nextCommandUs_) return false;

    uint8_t frame[FRAME_SIZE] = {0x7E, 0xFF, 0x06, command, 0x00, uint8_t(parameter >> 8),
                                 uint8_t(parameter), 0x00, 0x00, 0xEF};
    uint16_t checksum = -(frame[1] + frame[2] + frame[3] + frame[4] + frame[5] + frame[6]);
    frame[7] = uint8_t(checksum >> 8);
    frame[8] = uint8_t(checksum);

    // La espera empieza después de estimar el fin de la trama en la línea.
    int written = uart_tx_chars(PORT, reinterpret_cast<const char*>(frame), sizeof(frame));
    bool complete = written == FRAME_SIZE;
    nextCommandUs_ = esp_timer_get_time() + FRAME_WIRE_US + (complete ? settleUs : COMMAND_INTERVAL_US);

    if (complete) {
        if (command == CMD_SELECT_DEVICE) ESP_LOGI(TAG, "SD selection command sent");
        if (command == CMD_VOLUME) ESP_LOGI(TAG, "Volume %u command sent", unsigned(parameter));
        if (command == CMD_PLAY) ESP_LOGI(TAG, "Track %u command sent", unsigned(parameter));
    } else if (!txErrorLogged_) {
        ESP_LOGE(TAG, "UART1 TX error for command 0x%02X: %d/%d bytes", unsigned(command), written, FRAME_SIZE);
    }

    if (written > 0 && (complete || !txErrorLogged_)) {
        constexpr char digits[] = "0123456789ABCDEF";
        char hex[3 * FRAME_SIZE] = {};
        for (int i = 0; i < written; ++i) {
            hex[3 * i] = digits[frame[i] >> 4];
            hex[3 * i + 1] = digits[frame[i] & 0x0F];
            if (i + 1 < written) hex[3 * i + 2] = ' ';
        }
        ESP_LOGI(TAG, "TX %s", hex);
    }
    txErrorLogged_ = !complete;
    return complete;
}
