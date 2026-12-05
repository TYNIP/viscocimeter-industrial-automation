
#include <stdlib.h>
#include <string.h>

#include "ImageProcessing.h"
#include "roi_config.h"
#include "img_converters.h"
#include "jpeg_decoder.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

static const char *TAG = "IMAGE";

uint8_t *image_to_rgb(const camera_fb_t *frame)
{
    if (frame == NULL) return NULL;

    size_t size = frame->width * frame->height * 3;

    uint8_t *rgb = heap_caps_malloc(
        size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );

    if (rgb == NULL) return NULL;

    bool decoded;
    if (frame->format == PIXFORMAT_JPEG) {
        esp_jpeg_image_cfg_t config = {
            .indata = frame->buf,
            .indata_size = frame->len,
            .outbuf = rgb,
            .outbuf_size = size,
            .out_format = JPEG_IMAGE_FORMAT_RGB888,
            .out_scale = JPEG_IMAGE_SCALE_0
        };
        esp_jpeg_image_output_t output;
        decoded = esp_jpeg_decode(&config, &output) == ESP_OK &&
                  output.width == frame->width && output.height == frame->height;
    } else {
        decoded = fmt2rgb888_bounded(frame->buf, frame->len, frame->format, rgb, size);
    }

    if (!decoded) {

        free(rgb);
        return NULL;
    }

    return rgb;
}

void image_to_grayscale(uint8_t *rgb, size_t pixels)
{
    if (rgb == NULL) return;

    for (size_t i = 0; i < pixels; i++) {
        uint8_t r = rgb[i * 3];
        uint8_t g = rgb[i * 3 + 1];
        uint8_t b = rgb[i * 3 + 2];

        rgb[i] = (77 * r + 150 * g + 29 * b) >> 8;
    }
}

esp_err_t image_gaussian_blur(const uint8_t *src, uint8_t *dst, size_t width, size_t height)
{
    if (src == NULL || dst == NULL || width == 0 || height == 0 || width > SIZE_MAX / height) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t pixels = width * height;
    uintptr_t src_addr = (uintptr_t)src;
    uintptr_t dst_addr = (uintptr_t)dst;
    uintptr_t distance = src_addr < dst_addr ? dst_addr - src_addr : src_addr - dst_addr;
    if (pixels > UINTPTR_MAX - src_addr || pixels > UINTPTR_MAX - dst_addr || distance < pixels) {
        return ESP_ERR_INVALID_ARG;
    }

    for (size_t y = 0; y < height; y++) {
        const uint8_t *middle = src + y * width;
        const uint8_t *top = y == 0 ? middle : middle - width;
        const uint8_t *bottom = y + 1 == height ? middle : middle + width;
        uint8_t *output = dst + y * width;

        // Apply [1 2 1] vertically, then reuse the column sums horizontally.
        uint16_t center = top[0] + 2 * middle[0] + bottom[0];
        uint16_t left = center;
        for (size_t x = 0; x < width; x++) {
            size_t next = x + 1;
            uint16_t right = next == width ? center : top[next] + 2 * middle[next] + bottom[next];
            uint16_t sum = left + 2 * center + right;
            output[x] = (sum + 8) >> 4;
            left = center;
            center = right;
        }
    }
    return ESP_OK;
}

uint8_t *image_crop(
    const uint8_t *image,
    size_t width,
    size_t height,
    roi_t roi)
{
    if (image == NULL || !roi_is_valid(roi, width, height)) {

        ESP_LOGE(TAG, "Invalid ROI");
        return NULL;
    }

    uint8_t *crop = heap_caps_malloc(
        roi.width * roi.height,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );

    if (crop == NULL) return NULL;

    for (size_t y = 0; y < roi.height; y++) {
        memcpy(
            crop + y * roi.width,
            image + (roi.y + y) * width + roi.x,
            roi.width
        );
    }

    return crop;
}

void image_release(uint8_t *image)
{
    free(image);
}
