#pragma once

#include <cstdint>

constexpr int64_t ARDUINO_PANEL_CONFIRM_US = 3500000;
constexpr uint32_t ARDUINO_TOUCH_PROOF_PERIOD_MS = 60;
constexpr uint32_t ARDUINO_TOUCH_MAX_AGE_MS = 250;

/*  ESP32 */
// NEXTION
constexpr int NEXTION_BAUD = 9600;

// MOVIMIENTO MANUAL

constexpr int JOYSTICK_DEADZONE = 10;
constexpr int JOYSTICK_TIMEOUT_MS = 250;

// Avance de una estación por NEMA_NEXT. +1 = derecha, -1 = izquierda.
constexpr int NEMA_X_STATION_DIR = 1;
constexpr int NEMA_X_STATION_PULSES = 2133;
static_assert((NEMA_X_STATION_DIR == 1 || NEMA_X_STATION_DIR == -1) && NEMA_X_STATION_PULSES > 0);

// RECORRIDO DEL EJE Y
constexpr int NEMA_Y_MAX_STEPS = 4000;
constexpr int NEMA_Y_HOMING_SPEED = 300;
constexpr int NEMA_ACCELERATION = 6000;


constexpr unsigned AUTOMATIC_PLC_CONTRACT_REVISION = 0;
constexpr unsigned AUTOMATIC_HANDSHAKE_MS = 0;
constexpr unsigned AUTOMATIC_FEED_MAX_MS = 0;
constexpr unsigned AUTOMATIC_HOME_MAX_MS = 0; 
constexpr int AUTOMATIC_ROUTE_SETTLE_MS = -1;
constexpr double VISCOSITY_THRESHOLD_CP = 825.0;

// Manual viscometer acquisition at nominal 2 Hz.
constexpr uint32_t MEASUREMENT_WINDOW_MS = 15000;
constexpr unsigned MEASUREMENT_MIN_SAMPLES = 24;
constexpr uint32_t MEASUREMENT_MAX_GAP_MS = 1500;
constexpr uint32_t MEASUREMENT_FRESH_MS = 1500;

// PROCEDIMIENTO
constexpr int CAL_AIR_TIME_MS    = 2000;
constexpr int CAL_LIQUID_TIME_MS = 2000;

constexpr int STIR_TIME_MS    = 30000;
constexpr int MEASURE_TIME_MS = 5000;

constexpr int CLEAN_TIME_MS = 60000;
constexpr int DRY_TIME_MS   = 10000;

// COLOR SENSOR - per filter, in microseconds.
constexpr uint32_t COLOR_SAMPLING_TIME = 20000;
constexpr uint32_t COLOR_FILTER_SETTLE_US = 3000;
constexpr uint32_t COLOR_WINDOW_LATE_US = 4000;
// RGB classification references on a 0-255 scale.
constexpr int COLOR_MIN_PEAK = 85;
constexpr int COLOR_MIN_CHROMA = 45;
constexpr int COLOR_MAX_SECONDARY_PERCENT = 65;
constexpr int COLOR_BLACK_MAX_PEAK = 35;
constexpr int COLOR_WHITE_MIN_FLOOR = 205;
constexpr int COLOR_WHITE_MAX_CHROMA = 20;
constexpr int COLOR_YELLOW_MIN_LEVEL = 120;
constexpr int COLOR_YELLOW_MAX_BALANCE = 30;
constexpr int COLOR_ORANGE_MIN_RED = 140;
constexpr int COLOR_ORANGE_MIN_GREEN_PERCENT = 45;
constexpr int COLOR_ORANGE_MAX_GREEN_PERCENT = 75;
constexpr int COLOR_ORANGE_MIN_GREEN_BLUE_GAP = 25;
constexpr int64_t COLOR_FRESHNESS_US = 500000;
constexpr int64_t COLOR_LOG_INTERVAL_US = 500000;

constexpr float COLOR_BLACK_HZ[3] = {149.0f, 99.0f, 100.0f};
constexpr float COLOR_WHITE_HZ[3] = {1294.0f, 947.0f, 1146.0f};
constexpr float COLOR_MIN_COMPENSATED_PEAK = 0.15f;

// COMUNICACIÓN
constexpr int TELEMETRY_INTERVAL_MS = 500;
