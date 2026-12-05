#include <math.h>
#include <stdlib.h>

#include "ImageProcessing.h"
#include "roi_config.h"

enum {
    STRUCTURE_STRIDE = 2,
    MIN_SAMPLES = 16,
    MIN_EXPOSED_PERCENT = 75,
    MIN_PAIRED_PERCENT = 60,
    MIN_VARIANCE = 16, // Intensity squared.
    MIN_EDGE_PIXELS = 8,
    MIN_EDGE_PERCENT = 2, // Relative to the ROI area across both maps.
};

esp_err_t image_sobel_edges(const uint8_t *image, size_t width, size_t height, roi_t roi,
                            unsigned threshold, uint8_t *edges, size_t capacity)
{
    if (image == NULL || edges == NULL || height == 0 || width > SIZE_MAX / height ||
        !roi_is_valid(roi, width, height)) return ESP_ERR_INVALID_ARG;
    size_t count = roi.width * roi.height;
    if (capacity < count) return ESP_ERR_INVALID_SIZE;
    uintptr_t src = (uintptr_t)image;
    uintptr_t dst = (uintptr_t)edges;
    size_t pixels = width * height;
    if (pixels > UINTPTR_MAX - src || count > UINTPTR_MAX - dst ||
        (src <= dst ? dst - src < pixels : src - dst < count)) return ESP_ERR_INVALID_ARG;

    for (size_t y = 0; y < roi.height; y++) {
        const uint8_t *mid = image + (roi.y + y) * width + roi.x;
        const uint8_t *top = y == 0 ? mid : mid - width;
        const uint8_t *bottom = y + 1 == roi.height ? mid : mid + width;
        uint8_t *row = edges + y * roi.width;
        for (size_t x = 0; x < roi.width; x++) {
            size_t left = x == 0 ? x : x - 1;
            size_t right = x + 1 == roi.width ? x : x + 1;
            int gx = top[right] - top[left] + 2 * (mid[right] - mid[left]) +
                     bottom[right] - bottom[left];
            int gy = bottom[left] - top[left] + 2 * (bottom[x] - top[x]) +
                     bottom[right] - top[right];
            row[x] = (unsigned)(abs(gx) + abs(gy)) >= threshold;
        }
    }
    return ESP_OK;
}

static bool nearby_edge(const uint8_t *edges, size_t width, size_t height, size_t x, size_t y)
{
    size_t first = (x > 0 ? x - 1 : x);
    size_t last = x + 1 < width ? x + 1 : x;
    size_t bottom = y + 1 < height ? y + 1 : y;
    for (size_t row = y > 0 ? y - 1 : y; row <= bottom; row++) {
        for (size_t col = first; col <= last; col++) {
            if (edges[row * width + col]) return true;
        }
    }
    return false;
}

esp_err_t image_compare_edges(const uint8_t *current, const uint8_t *reference,
                              size_t width, size_t height, image_edge_change_t *change)
{
    if (change == NULL) return ESP_ERR_INVALID_ARG;
    *change = (image_edge_change_t){0};
    if (current == NULL || reference == NULL || width == 0 || height == 0 ||
        width > UINT32_MAX / 2 / height) return ESP_ERR_INVALID_ARG;

    unsigned edges = 0;
    unsigned changed = 0;
    for (size_t y = 0; y < height; y++) {
        for (size_t x = 0; x < width; x++) {
            size_t i = y * width + x;
            bool a = current[i] != 0;
            bool b = reference[i] != 0;
            edges += a + b;
            if (a && !b && !nearby_edge(reference, width, height, x, y)) changed++;
            if (b && !a && !nearby_edge(current, width, height, x, y)) changed++;
        }
    }
    if (edges >= MIN_EDGE_PIXELS && (uint64_t)100 * edges >= (uint64_t)MIN_EDGE_PERCENT * width * height) {
        change->valid = true;
        change->change_percent = 100.0f * changed / edges;
    }
    return ESP_OK;
}

esp_err_t image_roi_similarity(const uint8_t *current, const uint8_t *reference,
                               size_t width, size_t height, roi_t roi, unsigned clip_margin,
                               bool compute_correlation, image_similarity_t *similarity)
{
    if (similarity == NULL) return ESP_ERR_INVALID_ARG;
    *similarity = (image_similarity_t){0};
    if (current == NULL || reference == NULL || height == 0 || width > SIZE_MAX / height ||
        clip_margin >= 127 || !roi_is_valid(roi, width, height)) return ESP_ERR_INVALID_ARG;
    // Bound square sums before sampling, then widen the centered products to 64 bits.
    size_t cols = 1 + (roi.width - 1) / STRUCTURE_STRIDE;
    size_t rows = 1 + (roi.height - 1) / STRUCTURE_STRIDE;
    if (cols > UINT32_MAX / (255 * 255) / rows) return ESP_ERR_INVALID_SIZE;

    uint32_t total = 0, exposed_current = 0, exposed_ref = 0, n = 0;
    uint32_t sum_a = 0, sum_b = 0, sum_aa = 0, sum_bb = 0, sum_ab = 0;
    for (size_t y = 0; y < roi.height; y += STRUCTURE_STRIDE) {
        size_t first = (roi.y + y) * width + roi.x;
        size_t phase = roi.width > 1 ? (y / STRUCTURE_STRIDE) % STRUCTURE_STRIDE : 0;
        for (size_t x = phase; x < roi.width; x += STRUCTURE_STRIDE) {
            uint32_t a = current[first + x];
            uint32_t b = reference[first + x];
            bool valid_a = a > clip_margin && a < 255 - clip_margin;
            bool valid_b = b > clip_margin && b < 255 - clip_margin;
            total++;
            exposed_current += valid_a;
            exposed_ref += valid_b;
            if (compute_correlation && valid_a && valid_b) {
                n++;
                sum_a += a;
                sum_b += b;
                sum_aa += a * a;
                sum_bb += b * b;
                sum_ab += a * b;
            }
        }
    }
    similarity->quality_valid = total >= MIN_SAMPLES &&
        100 * exposed_current >= MIN_EXPOSED_PERCENT * total &&
        100 * exposed_ref >= MIN_EXPOSED_PERCENT * total;
    if (!similarity->quality_valid || n < MIN_SAMPLES || 100 * n < MIN_PAIRED_PERCENT * total) {
        return ESP_OK;
    }

    int64_t va = (int64_t)n * sum_aa - (int64_t)sum_a * sum_a;
    int64_t vb = (int64_t)n * sum_bb - (int64_t)sum_b * sum_b;
    int64_t minimum = (int64_t)MIN_VARIANCE * n * n;
    if (va < minimum || vb < minimum) return ESP_OK;
    int64_t covariance = (int64_t)n * sum_ab - (int64_t)sum_a * sum_b;
    float correlation = (float)covariance / sqrtf((float)va * (float)vb);
    if (isfinite(correlation)) {
        similarity->correlation = fmaxf(-1.0f, fminf(1.0f, correlation));
        similarity->correlation_valid = true;
    }
    return ESP_OK;
}
