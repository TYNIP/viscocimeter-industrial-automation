
#pragma once

#include "ImageProcessing.h"

#define ROI_COUNT 6
#define ROI_IMAGE_WIDTH 320
#define ROI_IMAGE_HEIGHT 240

// Load saved configuration at startup.
esp_err_t roi_load(void);

// Copy the active configuration.
void roi_get(roi_t rois[ROI_COUNT]);

// Persist and update configuration. Runtime callers use vision_save_rois().
esp_err_t roi_save(const roi_t rois[ROI_COUNT]);

bool roi_is_valid(roi_t roi, size_t width, size_t height);
