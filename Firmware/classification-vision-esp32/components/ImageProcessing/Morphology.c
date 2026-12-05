#include <stdlib.h>

#include "ImageProcessing.h"
#include "roi_config.h"

static bool disjoint_buffers(const uint8_t *a, size_t a_size, const uint8_t *b, size_t b_size)
{
    if (a == NULL || b == NULL) return false;
    uintptr_t a_addr = (uintptr_t)a;
    uintptr_t b_addr = (uintptr_t)b;
    if (a_size > UINTPTR_MAX - a_addr || b_size > UINTPTR_MAX - b_addr) return false;
    return a_addr <= b_addr ? b_addr - a_addr >= a_size : a_addr - b_addr >= b_size;
}

esp_err_t image_foreground_mask(const uint8_t *current, const uint8_t *reference,
                                size_t width, size_t height, roi_t roi, uint8_t threshold,
                                uint8_t *mask, size_t capacity)
{
    if (height == 0 || width > SIZE_MAX / height || !roi_is_valid(roi, width, height)) {
        return ESP_ERR_INVALID_ARG;
    }
    size_t pixels = width * height;
    size_t mask_size = roi.width * roi.height;
    if (capacity < mask_size) return ESP_ERR_INVALID_SIZE;
    if (!disjoint_buffers(current, pixels, mask, mask_size) ||
        !disjoint_buffers(reference, pixels, mask, mask_size)) {
        return ESP_ERR_INVALID_ARG;
    }

    for (size_t y = 0; y < roi.height; y++) {
        size_t first = (roi.y + y) * width + roi.x;
        uint8_t *row = mask + y * roi.width;
        for (size_t x = 0; x < roi.width; x++) {
            int difference = abs((int)current[first + x] - (int)reference[first + x]);
            row[x] = difference >= threshold;
        }
    }
    return ESP_OK;
}

static esp_err_t binary_3x3(const uint8_t *src, uint8_t *dst, size_t width, size_t height,
                            int min_foreground)
{
    if (width == 0 || height == 0 || width > SIZE_MAX / height) return ESP_ERR_INVALID_ARG;
    size_t pixels = width * height;
    if (!disjoint_buffers(src, pixels, dst, pixels)) return ESP_ERR_INVALID_ARG;

    for (size_t y = 0; y < height; y++) {
        const uint8_t *middle = src + y * width;
        const uint8_t *top = y == 0 ? middle : middle - width;
        const uint8_t *bottom = y + 1 == height ? middle : middle + width;
        uint8_t *output = dst + y * width;

        // Reuse vertical sums across the row. Replicate the first and last columns.
        int center = top[0] + middle[0] + bottom[0];
        int left = center;
        for (size_t x = 0; x < width; x++) {
            size_t next = x + 1;
            int right = next == width ? center : top[next] + middle[next] + bottom[next];
            output[x] = left + center + right >= min_foreground;
            left = center;
            center = right;
        }
    }
    return ESP_OK;
}

esp_err_t image_binary_erode(const uint8_t *src, uint8_t *dst, size_t width, size_t height)
{
    return binary_3x3(src, dst, width, height, 9);
}

esp_err_t image_binary_dilate(const uint8_t *src, uint8_t *dst, size_t width, size_t height)
{
    return binary_3x3(src, dst, width, height, 1);
}

esp_err_t image_binary_open(uint8_t *mask, uint8_t *scratch, size_t width, size_t height)
{
    esp_err_t err = image_binary_erode(mask, scratch, width, height);
    if (err != ESP_OK) return err;
    return image_binary_dilate(scratch, mask, width, height);
}

esp_err_t image_binary_close(uint8_t *mask, uint8_t *scratch, size_t width, size_t height)
{
    esp_err_t err = image_binary_dilate(mask, scratch, width, height);
    if (err != ESP_OK) return err;
    return image_binary_erode(scratch, mask, width, height);
}
