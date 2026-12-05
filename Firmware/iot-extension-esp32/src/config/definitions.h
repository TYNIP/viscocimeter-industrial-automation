#pragma once

#include "driver/gpio.h"


constexpr gpio_num_t RIGHT_EMPTY_PIN = GPIO_NUM_36;
constexpr gpio_num_t LEFT_EMPTY_PIN = GPIO_NUM_39;
constexpr gpio_num_t NEMA_NEXT_PIN = GPIO_NUM_32;
constexpr gpio_num_t EMERGENCY_STOP_PIN = GPIO_NUM_33;
constexpr gpio_num_t EMERGENCY_RESUME_PIN = GPIO_NUM_25;
constexpr gpio_num_t RESET_INITIAL_PIN = GPIO_NUM_26;   

constexpr gpio_num_t RIGHT_REQUEST_PIN = GPIO_NUM_13;
constexpr gpio_num_t LEFT_REQUEST_PIN = GPIO_NUM_14;
constexpr gpio_num_t INITIAL_READY_PIN = GPIO_NUM_16;
constexpr gpio_num_t FAN_PIN = GPIO_NUM_17;
constexpr gpio_num_t PUMP_PIN = GPIO_NUM_18;
constexpr gpio_num_t SERVO_1_PIN = GPIO_NUM_19;
constexpr gpio_num_t SERVO_2_PIN = GPIO_NUM_21;
constexpr gpio_num_t MEASUREMENT_DONE_PIN = GPIO_NUM_23;
constexpr gpio_num_t STORAGE_HIGH_FULL_PIN = GPIO_NUM_27;
constexpr gpio_num_t STORAGE_MEDIUM_FULL_PIN = GPIO_NUM_4;
constexpr gpio_num_t STORAGE_WASTE_FULL_PIN = GPIO_NUM_5;
