
#include <stdlib.h>
#include <string.h>

#include "Vision.h"
#include "Calibration.h"
#include "Camera.h"
#include "ImageProcessing.h"
#include "Fusion.h"
#include "config/vision_config.h"

#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#if (VISION_GAUSSIAN_BLUR_ENABLED && defined(VISION_LOG_GAUSSIAN_BLUR_TIME)) || \
    (VISION_ILLUMINATION_NORMALIZATION_ENABLED && defined(VISION_LOG_ILLUMINATION)) || \
    (VISION_MORPHOLOGY_ENABLED && defined(VISION_LOG_MORPHOLOGY)) || defined(VISION_LOG_FEATURES)
#include <inttypes.h>
#endif

static const char *TAG = "VISION";
// Grayscale occupies the first third of the RGB allocation. Use the next third for blur output.
enum { FRAME_PIXELS_OFFSET = VISION_GAUSSIAN_BLUR_ENABLED ? CALIBRATION_IMAGE_SIZE : 0 };
#if VISION_MORPHOLOGY_ENABLED || (VISION_FUSION_ENABLED && VISION_SOBEL_ENABLED)
// The QVGA RGB allocation has three image-sized regions. Only one holds active pixels.
enum {
    FRAME_MASK_OFFSET = CALIBRATION_IMAGE_SIZE - FRAME_PIXELS_OFFSET,
    FRAME_MASK_SCRATCH_OFFSET = 2 * CALIBRATION_IMAGE_SIZE
};
#endif
#if VISION_MORPHOLOGY_ENABLED
_Static_assert(VISION_MORPHOLOGY_OPENING_ITERATIONS >= 0, "Invalid opening iteration count");
_Static_assert(VISION_MORPHOLOGY_CLOSING_ITERATIONS >= 0, "Invalid closing iteration count");
#ifdef VISION_LOG_MORPHOLOGY
static bool morphology_logged;
#endif
#endif

_Static_assert(pdMS_TO_TICKS(VISION_PERIOD_MS) > 0, "Vision period must span at least one tick");
_Static_assert(VISION_CONFIRMATION_COUNT > 0, "Vision needs at least one confirmation");
_Static_assert(VISION_RESULT_TIMEOUT_MS > 0, "Vision timeout must be positive");
_Static_assert(CALIBRATION_FRAMES > 0 && CALIBRATION_FRAMES <= UINT16_MAX / UINT8_MAX,
               "Calibration sum must fit in uint16_t");
_Static_assert(CALIBRATION_CAPTURE_TIMEOUT_MS > 0, "Calibration timeout must be positive");

static SemaphoreHandle_t vision_mutex;
static uint8_t *reference;
static bool calibrating;
static vision_calibration_status_t reference_status = VISION_CALIBRATION_REQUIRED;
static uint32_t calibration_generation;
static vision_result_t latest[ROI_COUNT];
static vision_state_t candidate[ROI_COUNT];
static unsigned consecutive[ROI_COUNT];
static int64_t last_frame_us = -1;
static int64_t last_capture_us = -1;

typedef struct {
    int64_t capture, decode, blur, illumination, morphology, sobel, zncc, fusion;
#ifdef VISION_LOG_FEATURES
    vision_features_t features[ROI_COUNT];
    vision_state_t frame_states[ROI_COUNT];
    vision_result_t confirmed[ROI_COUNT];
#endif
} vision_timing_t;

static void clear_results(void)
{
    last_frame_us = -1;
    for (int i = 0; i < ROI_COUNT; i++) {
        latest[i] = (vision_result_t){ .state = VISION_UNKNOWN };
        candidate[i] = VISION_UNKNOWN;
        consecutive[i] = 0;
    }
}

static void invalidate_calibration(void)
{
    calibration_generation++;
    image_release(reference);
    reference = NULL;
    reference_status = VISION_CALIBRATION_REQUIRED;
    clear_results();
}

static bool frame_expired(int64_t timestamp)
{
    return esp_timer_get_time() - timestamp >= VISION_RESULT_TIMEOUT_MS * 1000LL;
}

static esp_err_t capture_vision_frame(
    const roi_t rois[ROI_COUNT], uint8_t **image, int64_t *timestamp, TickType_t wait,
    vision_timing_t *timing)
{
    int64_t phase = timing ? esp_timer_get_time() : 0;
    camera_fb_t *frame = camera_capture_wait(wait);
    if (timing) timing->capture = esp_timer_get_time() - phase;

    if (frame == NULL) return ESP_ERR_NOT_FOUND;
    if (frame->width != ROI_IMAGE_WIDTH || frame->height != ROI_IMAGE_HEIGHT) {
        camera_release(frame);
        return ESP_ERR_INVALID_SIZE;
    }

    *timestamp = frame->timestamp.tv_sec * 1000000LL + frame->timestamp.tv_usec;

    for (int i = 0; i < ROI_COUNT; i++) {
        if (!roi_is_valid(rois[i], frame->width, frame->height)) {
            camera_release(frame);
            return ESP_ERR_INVALID_SIZE;
        }
    }

    if (timing) phase = esp_timer_get_time();
    *image = image_to_rgb(frame);
    camera_release(frame);
    if (timing) timing->decode = esp_timer_get_time() - phase;

    if (*image == NULL) return ESP_FAIL;

    image_to_grayscale(*image, CALIBRATION_IMAGE_SIZE);

#if VISION_GAUSSIAN_BLUR_ENABLED
#ifdef VISION_LOG_GAUSSIAN_BLUR_TIME
    static bool timing_logged;
    xSemaphoreTake(vision_mutex, portMAX_DELAY);
    bool measure = !timing_logged;
    timing_logged = true;
    xSemaphoreGive(vision_mutex);
    int64_t started = measure ? esp_timer_get_time() : 0;
#endif
    if (timing) phase = esp_timer_get_time();
    esp_err_t err = image_gaussian_blur(*image, *image + FRAME_PIXELS_OFFSET,
                                       ROI_IMAGE_WIDTH, ROI_IMAGE_HEIGHT);
    if (timing) timing->blur = esp_timer_get_time() - phase;
#ifdef VISION_LOG_GAUSSIAN_BLUR_TIME
    if (measure && err == ESP_OK) {
        ESP_LOGI(TAG, "Gaussian blur took %" PRId64 " us", esp_timer_get_time() - started);
    }
#endif
    return err;
#else
    return ESP_OK;
#endif
}

static esp_err_t average_frames(const roi_t rois[ROI_COUNT], uint8_t **average)
{
    uint16_t *sums = heap_caps_calloc(
        CALIBRATION_IMAGE_SIZE, sizeof(*sums), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (sums == NULL) return ESP_ERR_NO_MEM;

    const int64_t deadline = esp_timer_get_time() + CALIBRATION_CAPTURE_TIMEOUT_MS * 1000LL;
    int64_t previous_timestamp = -1;
    esp_err_t err = ESP_OK;
    for (int i = 0; i < CALIBRATION_FRAMES; i++) {
        int64_t remaining_us = deadline - esp_timer_get_time();
        if (remaining_us <= 0) {
            err = ESP_ERR_TIMEOUT;
            break;
        }

        uint8_t *frame = NULL;
        int64_t timestamp;
        err = capture_vision_frame(rois, &frame, &timestamp, pdMS_TO_TICKS(remaining_us / 1000), NULL);
        if (esp_timer_get_time() >= deadline) {
            err = ESP_ERR_TIMEOUT;
        } else if (err == ESP_OK) {
            if (timestamp <= previous_timestamp || frame_expired(timestamp)) {
                err = ESP_ERR_INVALID_STATE;
            } else {
                const uint8_t *pixels = frame + FRAME_PIXELS_OFFSET;
                for (size_t pixel = 0; pixel < CALIBRATION_IMAGE_SIZE; pixel++) {
                    sums[pixel] += pixels[pixel];
                }
                previous_timestamp = timestamp;
            }
        }
        image_release(frame);
        if (err != ESP_OK) break;
    }

    if (err == ESP_OK) {
        *average = heap_caps_malloc(CALIBRATION_IMAGE_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (*average == NULL) {
            err = ESP_ERR_NO_MEM;
        } else {
            for (size_t i = 0; i < CALIBRATION_IMAGE_SIZE; i++) {
                (*average)[i] = (sums[i] + CALIBRATION_FRAMES / 2) / CALIBRATION_FRAMES;
            }
        }
    }
    free(sums);
    return err;
}

esp_err_t vision_calibrate(void)
{
    if (camera_acquisition_id() == 0) {
        ESP_LOGW(TAG, "Calibration requires verified camera settings and a stabilized frame");
        return ESP_ERR_INVALID_STATE;
    }

    roi_t rois[ROI_COUNT];
    xSemaphoreTake(vision_mutex, portMAX_DELAY);
    if (calibrating) {
        xSemaphoreGive(vision_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    calibrating = true;
    uint32_t generation = ++calibration_generation;
    clear_results();
    roi_get(rois);
    xSemaphoreGive(vision_mutex);

    ESP_LOGI(TAG, "Capturing %d calibration frames", CALIBRATION_FRAMES);
    uint8_t *image = NULL;
    esp_err_t err = average_frames(rois, &image);

    xSemaphoreTake(vision_mutex, portMAX_DELAY);
    if (err == ESP_OK) {
        if (generation != calibration_generation) {
            err = ESP_ERR_INVALID_STATE;
        } else {
            // Serialize committing the reference with ROI configuration updates.
            err = calibration_save(rois, image);
        }
        if (err == ESP_OK) {
            image_release(reference);
            reference = image;
            reference_status = VISION_CALIBRATION_SAVED;
            image = NULL;
        }
    }
    calibrating = false;
    clear_results();
    xSemaphoreGive(vision_mutex);

    image_release(image);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Calibration failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "Empty reference saved");
    return ESP_OK;
}

#if !VISION_MORPHOLOGY_ENABLED || (VISION_ILLUMINATION_NORMALIZATION_ENABLED && defined(VISION_LOG_ILLUMINATION))
static float calculate_score(
    const uint8_t *image,
    roi_t roi)
{
    size_t changed = 0;

    for (size_t y = 0; y < roi.height; y++) {
        for (size_t x = 0; x < roi.width; x++) {

            size_t index =
                (roi.y + y) * ROI_IMAGE_WIDTH + roi.x + x;

            int difference = abs(
                (int)image[index] -
                (int)reference[index]
            );

            if (difference >= PIXEL_THRESHOLD) {
                changed++;
            }
        }
    }

    return 100.0f * changed /
           (roi.width * roi.height);
}
#endif

#if VISION_MORPHOLOGY_ENABLED
typedef struct {
    size_t original;
    size_t opened;
    int64_t elapsed_us;
} morphology_stats_t;

static size_t count_foreground(const uint8_t *mask, size_t pixels)
{
    size_t count = 0;
    for (size_t i = 0; i < pixels; i++) count += mask[i];
    return count;
}

static esp_err_t foreground_score(const uint8_t *pixels, roi_t roi,
                                  uint8_t *mask, uint8_t *scratch, float *raw_score, float *score,
                                  morphology_stats_t *stats)
{
    esp_err_t err = image_foreground_mask(pixels, reference, ROI_IMAGE_WIDTH, ROI_IMAGE_HEIGHT,
                                         roi, PIXEL_THRESHOLD, mask, CALIBRATION_IMAGE_SIZE);
    if (err != ESP_OK) return err;

    size_t count = roi.width * roi.height;
    int64_t start = 0;
    size_t original = raw_score || stats ? count_foreground(mask, count) : 0;
    if (raw_score) *raw_score = 100.0f * original / count;
    if (stats != NULL) {
        stats->original = original;
        start = esp_timer_get_time();
    }
    for (int i = 0; i < VISION_MORPHOLOGY_OPENING_ITERATIONS; i++) {
        err = image_binary_open(mask, scratch, roi.width, roi.height);
        if (err != ESP_OK) return err;
    }
    if (stats != NULL) {
        stats->elapsed_us = esp_timer_get_time() - start;
        stats->opened = count_foreground(mask, count);
        start = esp_timer_get_time();
    }
    for (int i = 0; i < VISION_MORPHOLOGY_CLOSING_ITERATIONS; i++) {
        err = image_binary_close(mask, scratch, roi.width, roi.height);
        if (err != ESP_OK) return err;
    }
    if (stats != NULL) stats->elapsed_us += esp_timer_get_time() - start;

    *score = 100.0f * count_foreground(mask, count) / count;
    return ESP_OK;
}
#endif

#if !VISION_FUSION_ENABLED
static vision_result_t baseline_result(float score)
{
    vision_state_t state = score >= OCCUPANCY_THRESHOLD ? VISION_OCCUPIED :
        score < OCCUPANCY_THRESHOLD - UNCERTAINTY_MARGIN ? VISION_EMPTY : VISION_UNKNOWN;
    return (vision_result_t){ .state = state, .score = score };
}
#endif

static void update_result(int i, vision_result_t result)
{
    vision_state_t state = result.state;

    if (state != candidate[i] || state == VISION_UNKNOWN) {
        candidate[i] = state;
        consecutive[i] = 0;
    }
    if (state != VISION_UNKNOWN && consecutive[i] < VISION_CONFIRMATION_COUNT) {
        consecutive[i]++;
    }

    if (consecutive[i] < VISION_CONFIRMATION_COUNT) {
        state = VISION_UNKNOWN;
    }
    if (state != VISION_UNKNOWN && state != latest[i].state) {
        ESP_LOGI(TAG, "ROI %d: %s (%.2f%%)", i + 1,
                 state == VISION_OCCUPIED ? "OCCUPIED" : "EMPTY", result.score);
    }
    latest[i] = (vision_result_t){ .state = state, .score = result.score };
}

#if VISION_FUSION_ENABLED
static esp_err_t measure_structure(uint8_t *image, const roi_t rois[ROI_COUNT],
                                  vision_features_t features[ROI_COUNT], vision_timing_t *timing)
{
    const uint8_t *pixels = image + FRAME_PIXELS_OFFSET;
    for (int i = 0; i < ROI_COUNT; i++) {
        int64_t phase = timing ? esp_timer_get_time() : 0;
        esp_err_t err = image_roi_similarity(pixels, reference, ROI_IMAGE_WIDTH, ROI_IMAGE_HEIGHT,
            rois[i], VISION_ILLUMINATION_CLIP_MARGIN, VISION_ZNCC_ENABLED, &features[i].similarity);
        if (timing) timing->zncc += esp_timer_get_time() - phase;
        if (err != ESP_OK) return err;

#if VISION_SOBEL_ENABLED
        if (!features[i].similarity.quality_valid) continue;
        uint8_t *current_edges = image + FRAME_MASK_OFFSET;
        uint8_t *reference_edges = image + FRAME_MASK_SCRATCH_OFFSET;
        if (timing) phase = esp_timer_get_time();
        err = image_sobel_edges(pixels, ROI_IMAGE_WIDTH, ROI_IMAGE_HEIGHT, rois[i],
                               VISION_SOBEL_GRADIENT_THRESHOLD, current_edges, CALIBRATION_IMAGE_SIZE);
        if (err != ESP_OK) return err;
        err = image_sobel_edges(reference, ROI_IMAGE_WIDTH, ROI_IMAGE_HEIGHT, rois[i],
                               VISION_SOBEL_GRADIENT_THRESHOLD, reference_edges, CALIBRATION_IMAGE_SIZE);
        if (err != ESP_OK) return err;
        err = image_compare_edges(current_edges, reference_edges, rois[i].width,
                                  rois[i].height, &features[i].edge);
        if (timing) timing->sobel += esp_timer_get_time() - phase;
        if (err != ESP_OK) return err;
#endif
    }
    return ESP_OK;
}
#endif

// Called with vision_mutex held to keep the reference and ROI generation stable.
static esp_err_t evaluate_frame(uint8_t *image, const roi_t rois[ROI_COUNT], int64_t timestamp,
                                vision_timing_t *timing)
{
    if (frame_expired(timestamp)) return ESP_ERR_TIMEOUT;
    uint8_t *pixels = image + FRAME_PIXELS_OFFSET;
    vision_features_t features[ROI_COUNT] = {0};
#if VISION_FUSION_ENABLED
    // Preserve the Gaussian-filtered intensities for both structural methods.
    esp_err_t structure_err = measure_structure(image, rois, features, timing);
    if (structure_err != ESP_OK) return structure_err;
#endif
    bool intensity_valid = true;
#if VISION_ILLUMINATION_NORMALIZATION_ENABLED
    static const image_illumination_config_t config = {
        .stride = VISION_ILLUMINATION_SAMPLE_STRIDE,
        .roi_margin = VISION_ILLUMINATION_ROI_MARGIN,
        .min_samples = VISION_ILLUMINATION_MIN_SAMPLES,
        .clip_margin = VISION_ILLUMINATION_CLIP_MARGIN,
        .min_stddev = VISION_ILLUMINATION_MIN_STDDEV,
        .gain_min = VISION_ILLUMINATION_GAIN_MIN,
        .gain_max = VISION_ILLUMINATION_GAIN_MAX,
        .offset_max = VISION_ILLUMINATION_OFFSET_MAX
    };
    image_illumination_stats_t *stats = NULL;
#ifdef VISION_LOG_ILLUMINATION
    static bool logged;
    image_illumination_stats_t sample;
    float raw_scores[ROI_COUNT];
    int64_t start = 0;
    if (!logged) {
        logged = true;
        for (int i = 0; i < ROI_COUNT; i++) raw_scores[i] = calculate_score(pixels, rois[i]);
        stats = &sample;
        start = esp_timer_get_time();
    }
#endif
    int64_t phase = timing ? esp_timer_get_time() : 0;
    esp_err_t err = image_normalize_illumination(pixels, reference,
        ROI_IMAGE_WIDTH, ROI_IMAGE_HEIGHT, rois, &config, stats);
    if (timing) timing->illumination = esp_timer_get_time() - phase;
#ifdef VISION_LOG_ILLUMINATION
    if (stats != NULL) {
        ESP_LOGI(TAG, "Illumination %s (%" PRId64 " us) samples=%" PRIu32 "/%" PRIu32
                 " ref mean/std=%.2f/%.2f current mean/std=%.2f/%.2f gain=%.3f offset=%.2f",
                 err == ESP_OK ? (sample.brightness_only ? "brightness only" : "affine") : esp_err_to_name(err),
                 esp_timer_get_time() - start, sample.accepted_samples, sample.background_samples,
                 sample.reference_mean, sample.reference_stddev, sample.current_mean,
                 sample.current_stddev, sample.gain, sample.offset);
    }
#endif
    if (err != ESP_OK) {
#if VISION_FUSION_ENABLED
        if (err != ESP_ERR_NOT_SUPPORTED && err != ESP_ERR_INVALID_STATE) return err;
        intensity_valid = false;
#else
        return err;
#endif
    }
#endif

#if VISION_MORPHOLOGY_ENABLED && defined(VISION_LOG_MORPHOLOGY)
    bool report_morphology = intensity_valid && !morphology_logged;
    if (report_morphology) morphology_logged = true;
#endif
    for (int i = 0; intensity_valid && i < ROI_COUNT; i++) {
        vision_features_t *f = &features[i];
        f->intensity_valid = true;
#if VISION_MORPHOLOGY_ENABLED
        morphology_stats_t *morphology = NULL;
#ifdef VISION_LOG_MORPHOLOGY
        morphology_stats_t sample_stats;
        if (report_morphology) morphology = &sample_stats;
#endif
        int64_t mask_start = timing ? esp_timer_get_time() : 0;
        esp_err_t score_err = foreground_score(pixels, rois[i], image + FRAME_MASK_OFFSET,
            image + FRAME_MASK_SCRATCH_OFFSET,
            VISION_FUSION_ENABLED || timing ? &f->raw_percent : NULL, &f->cleaned_percent, morphology);
        if (timing) timing->morphology += esp_timer_get_time() - mask_start;
        if (score_err != ESP_OK) return score_err;
#ifdef VISION_LOG_MORPHOLOGY
        if (morphology != NULL) {
            size_t count = rois[i].width * rois[i].height;
            ESP_LOGI(TAG, "ROI %d foreground original=%.2f%% opened=%.2f%% closed/score=%.2f%% morphology=%" PRId64 " us",
                     i + 1, 100.0f * sample_stats.original / count,
                     100.0f * sample_stats.opened / count, f->cleaned_percent, sample_stats.elapsed_us);
        }
#endif
#else
        f->raw_percent = f->cleaned_percent = calculate_score(pixels, rois[i]);
#endif
#if VISION_ILLUMINATION_NORMALIZATION_ENABLED && defined(VISION_LOG_ILLUMINATION)
        if (stats != NULL) {
            ESP_LOGI(TAG, "ROI %d score %.2f%% before, %.2f%% after normalization",
                     i + 1, raw_scores[i],
                     VISION_MORPHOLOGY_ENABLED ? calculate_score(pixels, rois[i]) : f->cleaned_percent);
        }
#endif
    }

    vision_result_t decisions[ROI_COUNT];
    int64_t fusion_start = timing ? esp_timer_get_time() : 0;
    for (int i = 0; i < ROI_COUNT; i++) {
#if VISION_FUSION_ENABLED
        decisions[i] = vision_fuse(&features[i]);
#else
        decisions[i] = baseline_result(features[i].cleaned_percent);
#endif
    }
    if (timing) timing->fusion = esp_timer_get_time() - fusion_start;
    if (frame_expired(timestamp)) return ESP_ERR_TIMEOUT;
    if (last_frame_us >= 0 && frame_expired(last_frame_us)) clear_results();
    for (int i = 0; i < ROI_COUNT; i++) update_result(i, decisions[i]);
    last_frame_us = timestamp;
#ifdef VISION_LOG_FEATURES
    if (timing) {
        memcpy(timing->features, features, sizeof(features));
        memcpy(timing->confirmed, latest, sizeof(latest));
        for (int i = 0; i < ROI_COUNT; i++) {
            timing->frame_states[i] = decisions[i].state;
        }
    }
#endif
    return ESP_OK;
}

static esp_err_t detect_cycle(void)
{
    roi_t rois[ROI_COUNT];

    xSemaphoreTake(vision_mutex, portMAX_DELAY);
    if (reference == NULL || calibrating) {
        xSemaphoreGive(vision_mutex);
        return ESP_OK;
    }
    uint32_t generation = calibration_generation;
    roi_get(rois);
    xSemaphoreGive(vision_mutex);

    int64_t timestamp;
    uint8_t *image = NULL;
    vision_timing_t *timing = NULL;
#ifdef VISION_LOG_FEATURES
    static int64_t log_window_us;
    static unsigned completed;
    int64_t started = esp_timer_get_time();
    if (!log_window_us) log_window_us = started;
    vision_timing_t sample = {0};
    if (started - log_window_us >= VISION_FEATURE_LOG_INTERVAL_MS * 1000LL) timing = &sample;
    bool evaluated = false;
#endif
    esp_err_t err = capture_vision_frame(rois, &image, &timestamp, portMAX_DELAY, timing);

    xSemaphoreTake(vision_mutex, portMAX_DELAY);
    if (generation == calibration_generation) {
        if (err == ESP_OK) {
            if (timestamp <= last_capture_us) {
                err = ESP_ERR_INVALID_STATE;
            } else {
                last_capture_us = timestamp;
                err = evaluate_frame(image, rois, timestamp, timing);
#ifdef VISION_LOG_FEATURES
                evaluated = err == ESP_OK;
#endif
            }
        }
        if (err != ESP_OK) clear_results();
    } else {
        // Calibration or configuration changed while the camera was in use.
        err = ESP_OK;
    }
    xSemaphoreGive(vision_mutex);

    image_release(image);
#ifdef VISION_LOG_FEATURES
    if (evaluated) {
        completed++;
        if (timing) {
            // Time the cycle before writing the diagnostic snapshot to the serial console.
            int64_t finished = esp_timer_get_time();
            ESP_LOGI(TAG, "Frame timestamp=%" PRId64 " us capture=%" PRId64 " decode=%" PRId64 " blur=%" PRId64
                         " illum=%" PRId64 " mask/morph=%" PRId64 " Sobel=%" PRId64
                         " ZNCC/quality=%" PRId64 " fusion=%" PRId64 " total=%" PRId64
                         " completed Hz=%.2f stack free min=%u PSRAM free min=%u",
                timestamp, sample.capture, sample.decode, sample.blur, sample.illumination, sample.morphology,
                sample.sobel, sample.zncc, sample.fusion, finished - started,
                1000000.0 * completed / (finished - log_window_us),
                (unsigned)uxTaskGetStackHighWaterMark(NULL),
                (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM));
            for (int i = 0; i < ROI_COUNT; i++) {
                const vision_features_t *f = &sample.features[i];
                ESP_LOGI(TAG, "ROI %d raw=%.1f clean=%.1f Sobel=%.1f valid=%d ZNCC=%.3f valid=%d "
                             "illum=%s intensity=%d quality=%s score=%.1f frame=%d confirmed=%d",
                    i + 1, f->raw_percent, f->cleaned_percent, f->edge.change_percent, f->edge.valid,
                    f->similarity.correlation, f->similarity.correlation_valid,
                    !VISION_ILLUMINATION_NORMALIZATION_ENABLED ? "off" : f->intensity_valid ? "ok" : "invalid",
                    f->intensity_valid, !VISION_FUSION_ENABLED ? "unchecked" :
                        f->similarity.quality_valid ? "ok" : "invalid",
                    sample.confirmed[i].score, sample.frame_states[i], sample.confirmed[i].state);
            }
            completed = 0;
            log_window_us = finished;
        }
    }
#endif
    return err;
}

static void vision_task(void *arg)
{
    const TickType_t period = pdMS_TO_TICKS(VISION_PERIOD_MS);
    esp_err_t last_error = ESP_OK;
    unsigned cycles = 0, successful = 0;
    int64_t window = esp_timer_get_time();

    for (;;) {
        TickType_t start = xTaskGetTickCount();
#if VISION_MORPHOLOGY_ENABLED && defined(VISION_LOG_MORPHOLOGY)
        bool diagnostics_pending = !morphology_logged;
#endif
        esp_err_t err = detect_cycle();
        if (err != ESP_OK && err != last_error) {
            if (err == ESP_ERR_NOT_SUPPORTED) {
                ESP_LOGW(TAG, "Illumination normalization has too few reliable background samples");
            } else {
                ESP_LOGW(TAG, "Detection cycle failed: %s", esp_err_to_name(err));
            }
        }
        last_error = err;
        ++cycles;
        if (err == ESP_OK) ++successful;
        int64_t now = esp_timer_get_time();
        if (now - window >= 30000000) {
            ESP_LOGI(TAG, "Window ms=%u cycles=%u completed=%u", (unsigned)((now-window)/1000), cycles, successful);
            cycles = successful = 0;
            window = now;
        }
        TickType_t elapsed = xTaskGetTickCount() - start;
#if VISION_MORPHOLOGY_ENABLED && defined(VISION_LOG_MORPHOLOGY)
        if (diagnostics_pending && morphology_logged) {
            ESP_LOGI(TAG, "Detection cycle with morphology diagnostics took %u ms",
                     (unsigned)(elapsed * portTICK_PERIOD_MS));
        }
#endif
        vTaskDelay(elapsed < period ? period - elapsed : 1);
    }
}

esp_err_t vision_start(void)
{
    vision_mutex = xSemaphoreCreateMutex();
    if (vision_mutex == NULL) return ESP_ERR_NO_MEM;

    roi_t rois[ROI_COUNT];
    roi_get(rois);
    esp_err_t err = calibration_restore(rois, &reference);
    if (err == ESP_OK) {
        reference_status = VISION_CALIBRATION_RESTORED;
        ESP_LOGI(TAG, "Saved empty reference restored");
    } else {
        ESP_LOGI(TAG, "Calibration required (%s)", esp_err_to_name(err));
    }

    clear_results();
    if (xTaskCreate(vision_task, "vision", 4096, NULL, 6, NULL) != pdPASS) {
        invalidate_calibration();
        vSemaphoreDelete(vision_mutex);
        vision_mutex = NULL;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Detection task started (%d ms period)", VISION_PERIOD_MS);
    return ESP_OK;
}

vision_calibration_status_t vision_get_calibration_status(void)
{
    xSemaphoreTake(vision_mutex, portMAX_DELAY);
    vision_calibration_status_t status = calibrating ? VISION_CALIBRATION_IN_PROGRESS : reference_status;
    xSemaphoreGive(vision_mutex);
    return status;
}

esp_err_t vision_get_results(vision_result_t results[ROI_COUNT])
{
    return vision_get_results_with_freshness(results, NULL);
}

static esp_err_t copy_results(vision_result_t results[ROI_COUNT], bool *fresh, TickType_t wait)
{
    if (results == NULL) return ESP_ERR_INVALID_ARG;
    if (xSemaphoreTake(vision_mutex, wait) != pdTRUE) return ESP_ERR_TIMEOUT;
    if (last_frame_us >= 0 && frame_expired(last_frame_us)) {
        clear_results();
    }
    memcpy(results, latest, sizeof(latest));
    if (fresh != NULL) *fresh = last_frame_us >= 0;
    xSemaphoreGive(vision_mutex);
    return ESP_OK;
}

esp_err_t vision_get_results_with_freshness(vision_result_t results[ROI_COUNT], bool *fresh)
{
    return copy_results(results, fresh, portMAX_DELAY);
}

esp_err_t vision_try_get_results_with_freshness(vision_result_t results[ROI_COUNT], bool *fresh)
{
    return copy_results(results, fresh, 0);
}

esp_err_t vision_save_rois(const roi_t rois[ROI_COUNT])
{
    if (rois == NULL) return ESP_ERR_INVALID_ARG;

    roi_t previous[ROI_COUNT];
    xSemaphoreTake(vision_mutex, portMAX_DELAY);
    roi_get(previous);
    esp_err_t err = roi_save(rois);
    if (err == ESP_OK && memcmp(previous, rois, sizeof(previous)) != 0) {
        invalidate_calibration();
        ESP_LOGI(TAG, "ROI configuration changed; calibration required");
    }
    xSemaphoreGive(vision_mutex);
    return err;
}
