#pragma once

#include <cstdint>
#include <climits>

// MG996R positional classification, 50 Hz. Set each servo independently.
constexpr int SERVO_UNSET = INT_MIN;
constexpr int SERVO_NEUTRAL_DEG = 90;

struct ServoCalibration {
    int zeroDeg;
    bool reversed;         // Reverse the offset from neutral for this servo.
    int minDeg, maxDeg;    // Allowed shaft angles.
    int minUs, maxUs;      // Pulse widths at the two allowed angles.
};

constexpr ServoCalibration SERVO_CALIBRATION[2] = {
    {90, false, 80, 100, 1450, 1550}, // Servo 1, GPIO19
    {90, false, 80, 100, 1450, 1550}  // Servo 2, GPIO21
};

// Absolute targets within the confirmed 80..100 degree travel. Widen only after
// measuring each shaft and its safe pulse endpoints in SERVO_CALIBRATION.
constexpr int SERVO_HIGH[2]  = {80, 100};
constexpr int SERVO_LOW[2]   = {90, 90};
constexpr int SERVO_WASTE[2] = {100, 80};

constexpr unsigned UPDATE_INTERVAL_MS = 10;
constexpr uint32_t PUMP_TIME_MS = 5000;
constexpr uint32_t INPUT_QUALIFY_MS = 30;
constexpr int64_t IOT_SNAPSHOT_US = 1800000;
constexpr int64_t IOT_REPORT_FRESH_US = 3500000;

// Phase 1 Station radio timing. All link intervals are in microseconds.
constexpr uint8_t IOT_START_CHANNEL = 6;
constexpr int64_t IOT_CHANNEL_DWELL_US = 1200000;
constexpr int64_t IOT_HEALTH_PERIOD_US = 400000;
constexpr int64_t IOT_LINK_TIMEOUT_US = 2200000;
constexpr int64_t IOT_TX_GAP_US = 50000;
constexpr int64_t NEMA_NEXT_LIFETIME_US = IOT_HEALTH_PERIOD_US;
// Physical touch evidence, local hold lease, and maximum age of the IoT-issued STATUS proof.
constexpr int64_t IOT_REQUEST_EVIDENCE_US = 250000;
constexpr int64_t IOT_REQUEST_LEASE_US = 300000;
constexpr int64_t IOT_REQUEST_PROOF_US = 700000;
constexpr int64_t IOT_COMMAND_RETRY_US = 350000;
constexpr int64_t IOT_COMMAND_TIMEOUT_US = 1200000;
constexpr unsigned IOT_COMMAND_ATTEMPTS = 3;
