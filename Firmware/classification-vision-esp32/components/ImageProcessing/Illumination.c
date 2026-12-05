#include <math.h>

#include "ImageProcessing.h"
#include "roi_config.h"

enum {
    CORRECTION_SCALE = 256,
    RESIDUAL_BIN_WIDTH = 4,
    RESIDUAL_CENTER_BIN = 64,
    RESIDUAL_BINS = 2 * RESIDUAL_CENTER_BIN + 1,
    INLIER_RESIDUAL_MAX = 20,   // Intensity levels.
    FIT_RMS_MAX = 8,            // Intensity levels.
    MIN_USABLE_PERCENT = 60,
    MIN_INLIER_PERCENT = 70,
};

typedef struct {
    const uint8_t *current;
    const uint8_t *reference;
    size_t width;
    size_t height;
    const image_illumination_config_t *config;
    roi_t excluded[ROI_COUNT];
} background_t;

typedef struct {
    uint32_t background_count;
    uint32_t count;
    uint64_t current_sum;
    uint64_t reference_sum;
    uint64_t current_squares;
    uint64_t reference_squares;
    uint64_t cross_products;
} samples_t;

typedef struct {
    int32_t gain;
    int32_t offset;
} correction_t;

static bool outside_rois(const roi_t rois[ROI_COUNT], size_t x, size_t y)
{
    for (int i = 0; i < ROI_COUNT; i++) {
        const roi_t *r = &rois[i];
        if (x >= r->x && x - r->x < r->width && y >= r->y && y - r->y < r->height) return false;
    }
    return true;
}

static size_t expand_end(size_t end, size_t limit, size_t margin)
{
    return margin >= limit - end ? limit : end + margin;
}

static void sample_background(const background_t *bg, const correction_t *seed,
                              uint32_t histogram[RESIDUAL_BINS], samples_t *samples)
{
    const size_t stride = bg->config->stride;
    const unsigned clip = bg->config->clip_margin;
    for (size_t y = 0; y < bg->height; y += stride) {
        for (size_t x = 0; x < bg->width; x += stride) {
            if (!outside_rois(bg->excluded, x, y)) continue;
            if (samples != NULL) samples->background_count++;

            size_t index = y * bg->width + x;
            uint32_t current = bg->current[index];
            uint32_t reference = bg->reference[index];
            if (current <= clip || current >= 255 - clip ||
                reference <= clip || reference >= 255 - clip) continue;

            if (seed != NULL) {
                int32_t residual = (int32_t)reference * CORRECTION_SCALE -
                                   (seed->gain * (int32_t)current + seed->offset);
                if (histogram != NULL) {
                    int bin = residual / (CORRECTION_SCALE * RESIDUAL_BIN_WIDTH) + RESIDUAL_CENTER_BIN;
                    if (bin < 0) bin = 0;
                    if (bin >= RESIDUAL_BINS) bin = RESIDUAL_BINS - 1;
                    histogram[bin]++;
                    continue;
                }
                if (residual < -INLIER_RESIDUAL_MAX * CORRECTION_SCALE ||
                    residual > INLIER_RESIDUAL_MAX * CORRECTION_SCALE) continue;
            }

            samples->count++;
            samples->current_sum += current;
            samples->reference_sum += reference;
            samples->current_squares += current * current;
            samples->reference_squares += reference * reference;
            samples->cross_products += current * reference;
        }
    }
}

static float estimate_correction(const samples_t *samples, float min_stddev,
                                 image_illumination_stats_t *stats)
{
    float scale = 1.0f / samples->count;
    float current_mean = samples->current_sum * scale;
    float reference_mean = samples->reference_sum * scale;
    float current_var = fmaxf(0.0f, samples->current_squares * scale - current_mean * current_mean);
    float reference_var = fmaxf(0.0f, samples->reference_squares * scale - reference_mean * reference_mean);
    float covariance = samples->cross_products * scale - current_mean * reference_mean;

    stats->current_mean = current_mean;
    stats->reference_mean = reference_mean;
    stats->current_stddev = sqrtf(current_var);
    stats->reference_stddev = sqrtf(reference_var);
    stats->accepted_samples = samples->count;
    stats->brightness_only = stats->current_stddev < min_stddev || stats->reference_stddev < min_stddev;
    stats->gain = stats->brightness_only ? 1.0f : stats->reference_stddev / stats->current_stddev;
    stats->offset = reference_mean - stats->gain * current_mean;

    return reference_var + stats->gain * (stats->gain * current_var - 2.0f * covariance);
}

static bool fixed_correction(const image_illumination_stats_t *stats, correction_t *correction)
{
    float gain = stats->gain * CORRECTION_SCALE;
    float offset = stats->offset * CORRECTION_SCALE;
    // Leave room for 8-bit input, rounding and the residual median shift.
    if (!(gain >= 0.0f && gain <= INT32_MAX / 512 &&
          fabsf(offset) <= INT32_MAX / 4)) return false;
    correction->gain = (int32_t)(gain + 0.5f);
    correction->offset = (int32_t)(offset + (offset < 0.0f ? -0.5f : 0.5f));
    return true;
}

static int32_t median_residual(const uint32_t histogram[RESIDUAL_BINS], uint32_t count)
{
    uint32_t cumulative = 0;
    for (int bin = 0; bin < RESIDUAL_BINS; bin++) {
        cumulative += histogram[bin];
        if (cumulative > count / 2) {
            return (bin - RESIDUAL_CENTER_BIN) * RESIDUAL_BIN_WIDTH * CORRECTION_SCALE;
        }
    }
    return 0;
}

static bool enough_samples(uint32_t count, uint32_t total, uint32_t minimum, unsigned percent)
{
    return count >= minimum && (uint64_t)count * 100 >= (uint64_t)total * percent;
}

esp_err_t image_normalize_illumination(uint8_t *current, const uint8_t *reference,
                                       size_t width, size_t height, const roi_t *rois,
                                       const image_illumination_config_t *config,
                                       image_illumination_stats_t *stats)
{
    if (stats != NULL) *stats = (image_illumination_stats_t){0};
    if (current == NULL || reference == NULL || rois == NULL || config == NULL ||
        width == 0 || height == 0 || width > SIZE_MAX / height ||
        config->stride == 0 || config->min_samples == 0 || config->clip_margin >= 127 ||
        !(config->min_stddev > 0.0f && isfinite(config->min_stddev) &&
          config->gain_min > 0.0f && config->gain_max >= config->gain_min &&
          isfinite(config->gain_max) && config->offset_max >= 0.0f && isfinite(config->offset_max))) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t pixels = width * height;
    uintptr_t c = (uintptr_t)current;
    uintptr_t r = (uintptr_t)reference;
    uintptr_t distance = c < r ? r - c : c - r;
    size_t sample_cols = 1 + (width - 1) / config->stride;
    size_t sample_rows = 1 + (height - 1) / config->stride;
    if (pixels > UINTPTR_MAX - c || pixels > UINTPTR_MAX - r || distance < pixels ||
        sample_cols > UINT32_MAX / sample_rows ||
        config->stride > SIZE_MAX - width || config->stride > SIZE_MAX - height) {
        return ESP_ERR_INVALID_ARG;
    }

    background_t bg = { .current = current, .reference = reference,
                        .width = width, .height = height, .config = config };
    for (int i = 0; i < ROI_COUNT; i++) {
        roi_t roi = rois[i];
        if (!roi_is_valid(roi, width, height)) return ESP_ERR_INVALID_ARG;
        size_t margin = config->roi_margin;
        size_t left = roi.x > margin ? roi.x - margin : 0;
        size_t top = roi.y > margin ? roi.y - margin : 0;
        size_t right = expand_end(roi.x + roi.width, width, margin);
        size_t bottom = expand_end(roi.y + roi.height, height, margin);
        bg.excluded[i] = (roi_t){ left, top, right - left, bottom - top };
    }

    samples_t initial = {0};
    sample_background(&bg, NULL, NULL, &initial);
    image_illumination_stats_t estimate = {
        .background_samples = initial.background_count, .accepted_samples = initial.count
    };
    if (stats != NULL) *stats = estimate;
    if (!enough_samples(initial.count, initial.background_count, config->min_samples, MIN_USABLE_PERCENT)) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    // Recenter the initial fit using the median paired residual, then fit only inliers.
    estimate_correction(&initial, config->min_stddev, &estimate);
    correction_t seed;
    if (!fixed_correction(&estimate, &seed)) return ESP_ERR_INVALID_STATE;
    uint32_t histogram[RESIDUAL_BINS] = {0};
    sample_background(&bg, &seed, histogram, NULL);
    seed.offset += median_residual(histogram, initial.count);

    samples_t inliers = {0};
    sample_background(&bg, &seed, NULL, &inliers);
    estimate.accepted_samples = inliers.count;
    if (stats != NULL) *stats = estimate;
    if (!enough_samples(inliers.count, initial.count, config->min_samples, MIN_INLIER_PERCENT)) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    float residual_var = estimate_correction(&inliers, config->min_stddev, &estimate);
    if (stats != NULL) *stats = estimate;
    correction_t correction;
    if (!isfinite(residual_var) || residual_var > FIT_RMS_MAX * FIT_RMS_MAX ||
        estimate.gain < config->gain_min || estimate.gain > config->gain_max ||
        fabsf(estimate.offset) > config->offset_max || !fixed_correction(&estimate, &correction)) {
        return ESP_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < pixels; i++) {
        int32_t rounded = correction.gain * current[i] + correction.offset + CORRECTION_SCALE / 2;
        if (rounded <= 0) {
            current[i] = 0;
        } else if (rounded >= 255 * CORRECTION_SCALE) {
            current[i] = 255;
        } else {
            current[i] = rounded / CORRECTION_SCALE;
        }
    }
    return ESP_OK;
}
