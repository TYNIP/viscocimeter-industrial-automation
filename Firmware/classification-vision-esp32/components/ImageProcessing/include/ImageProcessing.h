
#pragma once

#include "esp_camera.h"

typedef struct {
    size_t x;
    size_t y;
    size_t width;
    size_t height;
} roi_t;

// Convert a frame still held by the caller to RGB888.
uint8_t *image_to_rgb(const camera_fb_t *frame);

// Convert RGB888 to grayscale
void image_to_grayscale(uint8_t *rgb, size_t pixels);

// Compatibility ID for the 3x3 binomial kernel, replicated borders and half-up rounding.
#define IMAGE_GAUSSIAN_BLUR_PROFILE UINT32_C(0x47530101)

// Filter grayscale buffers of width * height bytes. Source and destination must not overlap.
esp_err_t image_gaussian_blur(const uint8_t *src, uint8_t *dst, size_t width, size_t height);

typedef struct {
    size_t stride;              // Pixels between samples in both axes.
    size_t roi_margin;          // Pixels excluded outside each ROI.
    uint32_t min_samples;
    uint8_t clip_margin;        // Intensity levels excluded at either end of 0-255.
    float min_stddev;           // Intensity levels needed to estimate contrast.
    float gain_min;
    float gain_max;
    float offset_max;           // Maximum absolute offset in intensity levels.
} image_illumination_config_t;

typedef struct {
    uint32_t background_samples;
    uint32_t accepted_samples;
    float reference_mean;
    float current_mean;
    float reference_stddev;
    float current_stddev;
    float gain;
    float offset;
    bool brightness_only;
} image_illumination_stats_t;

// Use the six active ROIs to exclude background samples. Modify current only on success.
// ESP_ERR_NOT_SUPPORTED indicates insufficient usable background.
esp_err_t image_normalize_illumination(uint8_t *current, const uint8_t *reference,
                                       size_t width, size_t height, const roi_t *rois,
                                       const image_illumination_config_t *config,
                                       image_illumination_stats_t *stats);

// Write a packed 0/1 mask for one ROI. The mask must be separate from both images.
esp_err_t image_foreground_mask(const uint8_t *current, const uint8_t *reference,
                                size_t width, size_t height, roi_t roi, uint8_t threshold,
                                uint8_t *mask, size_t capacity);

// Binary 3x3 operations with replicated borders. Buffers hold width * height 0/1 pixels.
// Source and destination (or mask and scratch) must not overlap.
esp_err_t image_binary_erode(const uint8_t *src, uint8_t *dst, size_t width, size_t height);
esp_err_t image_binary_dilate(const uint8_t *src, uint8_t *dst, size_t width, size_t height);
esp_err_t image_binary_open(uint8_t *mask, uint8_t *scratch, size_t width, size_t height);
esp_err_t image_binary_close(uint8_t *mask, uint8_t *scratch, size_t width, size_t height);

typedef struct {
    float change_percent;
    bool valid;
} image_edge_change_t;

typedef struct {
    float correlation;
    bool quality_valid;
    bool correlation_valid;
} image_similarity_t;

// Sobel L1 threshold in native gradient units. Pack a 0/1 edge map with replicated ROI borders.
esp_err_t image_sobel_edges(const uint8_t *image, size_t width, size_t height, roi_t roi,
                            unsigned threshold, uint8_t *edges, size_t capacity);

// Compare packed edge maps with one pixel of spatial tolerance in each direction.
esp_err_t image_compare_edges(const uint8_t *current, const uint8_t *reference,
                              size_t width, size_t height, image_edge_change_t *change);

// Sample paired grayscale pixels for exposure quality and optional ZNCC.
esp_err_t image_roi_similarity(const uint8_t *current, const uint8_t *reference,
                               size_t width, size_t height, roi_t roi, unsigned clip_margin,
                               bool compute_correlation, image_similarity_t *similarity);

// Extract a grayscale region
uint8_t *image_crop(
    const uint8_t *image,
    size_t width,
    size_t height,
    roi_t roi
);

// Release image memory
void image_release(uint8_t *image);
