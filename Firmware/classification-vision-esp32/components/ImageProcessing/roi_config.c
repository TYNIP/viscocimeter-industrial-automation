
#include <string.h>

#include "roi_config.h"
#include "nvs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "ROI";

static const roi_t DEFAULT_ROIS[ROI_COUNT] = {
    { 10,  10, 90, 100 },
    { 10, 130, 90, 100 },

    {115,  10, 90, 100 },
    {115, 130, 90, 100 },

    {220,  10, 90, 100 },
    {220, 130, 90, 100 }
};

static roi_t storage_rois[ROI_COUNT];
static portMUX_TYPE roi_lock = portMUX_INITIALIZER_UNLOCKED;

void roi_get(roi_t rois[ROI_COUNT])
{
    taskENTER_CRITICAL(&roi_lock);
    memcpy(rois, storage_rois, sizeof(storage_rois));
    taskEXIT_CRITICAL(&roi_lock);
}

bool roi_is_valid(roi_t roi, size_t width, size_t height)
{
    return roi.width > 0 &&
           roi.height > 0 &&
           roi.x < width &&
           roi.y < height &&
           roi.width <= width - roi.x &&
           roi.height <= height - roi.y;
}

esp_err_t roi_load(void)
{
    memcpy(storage_rois, DEFAULT_ROIS, sizeof(storage_rois));

    nvs_handle_t handle;

    esp_err_t err = nvs_open(
        "vision", NVS_READONLY, &handle
    );

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "Using default ROI configuration");
        return ESP_OK;
    }

    if (err != ESP_OK) return err;

    roi_t saved[ROI_COUNT];
    size_t size = sizeof(saved);

    err = nvs_get_blob(
        handle, "rois_v1", saved, &size
    );

    nvs_close(handle);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "Using default ROI configuration");
        return ESP_OK;
    }

    if (err != ESP_OK) return err;

    if (size != sizeof(saved)) {
        return ESP_ERR_INVALID_SIZE;
    }

    for (int i = 0; i < ROI_COUNT; i++) {
        if (!roi_is_valid(saved[i], ROI_IMAGE_WIDTH, ROI_IMAGE_HEIGHT)) {
            return ESP_ERR_INVALID_ARG;
        }
    }

    memcpy(storage_rois, saved, sizeof(saved));

    ESP_LOGI(TAG, "Saved ROI configuration loaded");

    return ESP_OK;
}

esp_err_t roi_save(const roi_t rois[ROI_COUNT])
{
    if (rois == NULL) return ESP_ERR_INVALID_ARG;

    for (int i = 0; i < ROI_COUNT; i++) {
        if (!roi_is_valid(rois[i], ROI_IMAGE_WIDTH, ROI_IMAGE_HEIGHT)) {
            return ESP_ERR_INVALID_ARG;
        }
    }

    nvs_handle_t handle;

    esp_err_t err = nvs_open(
        "vision", NVS_READWRITE, &handle
    );

    if (err != ESP_OK) return err;

    err = nvs_set_blob(
        handle,
        "rois_v1",
        rois,
        sizeof(storage_rois)
    );

    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);

    if (err != ESP_OK) return err;

    taskENTER_CRITICAL(&roi_lock);
    memcpy(storage_rois, rois, sizeof(storage_rois));
    taskEXIT_CRITICAL(&roi_lock);

    ESP_LOGI(TAG, "ROI configuration saved to NVS");

    return ESP_OK;
}
