#pragma once

#include "roi_config.h"

#define CALIBRATION_IMAGE_SIZE (ROI_IMAGE_WIDTH * ROI_IMAGE_HEIGHT)

// Restore a compatible reference into a caller-owned PSRAM buffer.
esp_err_t calibration_restore(const roi_t rois[ROI_COUNT], uint8_t **image);

// Save and verify a reference before returning success.
esp_err_t calibration_save(const roi_t rois[ROI_COUNT], const uint8_t *image);
