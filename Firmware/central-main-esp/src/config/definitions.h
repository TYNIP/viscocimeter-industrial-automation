#pragma once

#include "driver/gpio.h"

/* ESP CENTRAL */

// NEMA X — Movimiento del carrusel
constexpr gpio_num_t NEMA_X_STEP = GPIO_NUM_18;
constexpr gpio_num_t NEMA_X_DIR  = GPIO_NUM_14;

// NEMA Y — Elevación del cilindro
constexpr gpio_num_t NEMA_Y_STEP = GPIO_NUM_4;
constexpr gpio_num_t NEMA_Y_DIR  = GPIO_NUM_15;
constexpr gpio_num_t NEMA_Y_LIMIT_SWITCH = GPIO_NUM_35;

constexpr bool NEMA_Y_POSITIVE_IS_UP = true;

// Velocidades máximas en pulsos STEP/s.
constexpr int NEMA_X_MAX_SPEED = 2000;
constexpr int NEMA_Y_MAX_SPEED = 3000;

// NEXTION — UART
constexpr gpio_num_t NEXTION_TX = GPIO_NUM_17;
constexpr gpio_num_t NEXTION_RX = GPIO_NUM_16;

// LCD — I2C
constexpr gpio_num_t LCD_SDA = GPIO_NUM_21;
constexpr gpio_num_t LCD_SCL = GPIO_NUM_22;

// Audio — PCB Rev D.
constexpr gpio_num_t DFPLAYER_TX = GPIO_NUM_25;
constexpr gpio_num_t DFPLAYER_POWER = GPIO_NUM_26;
constexpr gpio_num_t BUZZER_PIN = GPIO_NUM_23;

// COLOR SENSOR - S2, S3, OUT. Setup checks current GPIO ownership.
constexpr uint8_t COLORSENSOR_PINS[] = {GPIO_NUM_19, GPIO_NUM_13, GPIO_NUM_34};

// GPIO27, GPIO32 y GPIO33 reservados para U4 (RS-485).

constexpr uint8_t IOT_EXTENSION_MAC[6] = {0xD4, 0xE9, 0xF4, 0xC3, 0x10, 0x08};

/* ESP32 - S3 EYE */

constexpr uint8_t VISION_CHANNEL = 6;
constexpr int64_t VISION_TIMEOUT_US = 3000000;
constexpr uint8_t VISION_CAMERA_MAC[6] = {
    0x28, 0x84, 0x85, 0x5A, 0xD5, 0xE0
};

