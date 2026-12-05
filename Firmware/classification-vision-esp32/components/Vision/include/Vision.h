
#pragma once

#include <stdbool.h>

#include "esp_err.h"
#include "roi_config.h"

typedef enum {
    VISION_UNKNOWN = -1,
    VISION_EMPTY = 0,
    VISION_OCCUPIED = 1
} vision_state_t;

typedef struct {
    vision_state_t state;
    float score; // 0-100 corroborated change in fusion mode, foreground percent in baseline mode.
} vision_result_t;

typedef enum {
    VISION_CALIBRATION_REQUIRED,
    VISION_CALIBRATION_IN_PROGRESS,
    VISION_CALIBRATION_RESTORED,
    VISION_CALIBRATION_SAVED
} vision_calibration_status_t;

// Start the autonomous detection task after camera and ROI initialization.
esp_err_t vision_start(void);

// Capture, persist and replace the empty storage reference.
esp_err_t vision_calibrate(void);

vision_calibration_status_t vision_get_calibration_status(void);

// Copy the latest results, including UNKNOWN when unavailable or expired.
esp_err_t vision_get_results(vision_result_t results[ROI_COUNT]);

// Copy the same results and optionally report frame freshness in the same snapshot.
esp_err_t vision_get_results_with_freshness(vision_result_t results[ROI_COUNT], bool *fresh);
esp_err_t vision_try_get_results_with_freshness(vision_result_t results[ROI_COUNT], bool *fresh);

// Persist the ROI configuration and invalidate calibration if it changed.
esp_err_t vision_save_rois(const roi_t rois[ROI_COUNT]);
