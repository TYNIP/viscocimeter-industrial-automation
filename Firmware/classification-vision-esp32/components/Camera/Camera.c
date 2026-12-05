#include <inttypes.h>

#include "Camera.h"
#include "camera_pins.h"
#include "config/camera_config.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "CAMERA";
static SemaphoreHandle_t camera_mutex;
static uint32_t acquisition_id;

_Static_assert(CAMERA_JPEG_QUALITY >= 0 && CAMERA_JPEG_QUALITY <= 63, "Invalid JPEG quality");
_Static_assert(CAMERA_GAIN_CEILING_RAW >= 0x10 && CAMERA_GAIN_CEILING_RAW <= 0x3ff,
               "OV3660 gain ceiling must fit the real-gain field");

static bool set_sensor_setting(sensor_t *sensor, const char *name,
                               int (*set)(sensor_t *, int), int value)
{
    if (set == NULL) {
        ESP_LOGE(TAG, "%s is unavailable on this sensor", name);
        return false;
    }
    int result = set(sensor, value);
    if (result != 0) {
        ESP_LOGE(TAG, "Setting %s to %d failed (%d)", name, value, result);
        return false;
    }
    return true;
}

static bool configure_ov3660(sensor_t *sensor, int *gain)
{
    if (sensor->id.PID != OV3660_PID ||
        sensor->pixformat != PIXFORMAT_JPEG || sensor->status.framesize != CAMERA_FRAME_SIZE) {
        ESP_LOGE(TAG, "Unexpected sensor, pixel format, or frame size");
        return false;
    }

    if (!set_sensor_setting(sensor, "JPEG quality", sensor->set_quality, CAMERA_JPEG_QUALITY) ||
        !set_sensor_setting(sensor, "automatic exposure", sensor->set_exposure_ctrl, 1) ||
        !set_sensor_setting(sensor, "automatic gain", sensor->set_gain_ctrl, 1) ||
        !set_sensor_setting(sensor, "automatic white balance", sensor->set_whitebal, 1)) {
        return false;
    }

    // At neutral values keep the driver's existing ISP tables and sharpness.
    const camera_status_t *status = &sensor->status;
    if ((status->ae_level != CAMERA_EXPOSURE_COMPENSATION &&
         !set_sensor_setting(sensor, "exposure compensation", sensor->set_ae_level,
                             CAMERA_EXPOSURE_COMPENSATION)) ||
        (status->brightness != CAMERA_BRIGHTNESS &&
         !set_sensor_setting(sensor, "brightness", sensor->set_brightness, CAMERA_BRIGHTNESS)) ||
        (status->contrast != CAMERA_CONTRAST &&
         !set_sensor_setting(sensor, "contrast", sensor->set_contrast, CAMERA_CONTRAST)) ||
        (status->saturation != CAMERA_SATURATION &&
         !set_sensor_setting(sensor, "saturation", sensor->set_saturation, CAMERA_SATURATION))) {
        return false;
    }

    if (sensor->set_gainceiling == NULL || sensor->get_reg == NULL) {
        ESP_LOGE(TAG, "Gain ceiling write or readback is unavailable");
        return false;
    }
    // esp32-camera 2.1.9 passes this value straight to the OV3660 registers.
    int result = sensor->set_gainceiling(sensor, (gainceiling_t)CAMERA_GAIN_CEILING_RAW);
    if (result != 0) {
        ESP_LOGE(TAG, "Setting gain ceiling failed (%d)", result);
        return false;
    }
    *gain = sensor->get_reg(sensor, 0x3a18, 0x3ff);
    if (*gain != CAMERA_GAIN_CEILING_RAW) {
        ESP_LOGE(TAG, "Gain ceiling readback was %d, expected %d", *gain, CAMERA_GAIN_CEILING_RAW);
        return false;
    }

    int quality = sensor->get_reg(sensor, 0x4407, 0x3f);
    if (quality != CAMERA_JPEG_QUALITY) {
        ESP_LOGE(TAG, "JPEG quality readback was %d, expected %d", quality, CAMERA_JPEG_QUALITY);
        return false;
    }
    return true;
}

static uint32_t identify_acquisition(const sensor_t *sensor, unsigned gain)
{
    const camera_status_t *s = &sensor->status;
    const uint32_t settings[] = {
        sensor->id.PID, sensor->pixformat, s->framesize, sensor->xclk_freq_hz, s->quality,
        s->aec, s->aec2, s->agc, s->awb, s->awb_gain, s->wb_mode, gain, (uint32_t)s->ae_level,
        (uint32_t)s->brightness, (uint32_t)s->contrast, (uint32_t)s->saturation,
        (uint32_t)s->sharpness, s->denoise, s->hmirror, s->vflip, s->scale, s->binning,
        s->dcw, s->bpc, s->wpc, s->raw_gma, s->lenc, s->special_effect, s->colorbar
    };
    // Hash explicit little-endian fields so structure padding cannot affect compatibility.
    uint32_t hash = UINT32_C(2166136261);
    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); i++) {
        for (unsigned shift = 0; shift < 32; shift += 8) {
            hash ^= (settings[i] >> shift) & 0xff;
            hash *= UINT32_C(16777619);
        }
    }
    return hash == 0 ? 1 : hash;
}

static bool stabilize_camera(void)
{
    int64_t settled_after = esp_timer_get_time() + CAMERA_STABILIZATION_MS * 1000LL;
    int64_t deadline = settled_after + CAMERA_STABILIZATION_FRAME_WAIT_MS * 1000LL;
    vTaskDelay(pdMS_TO_TICKS(CAMERA_STABILIZATION_MS));

    while (esp_timer_get_time() < deadline) {
        if (!esp_camera_available_frames()) {
            vTaskDelay(1);
            continue;
        }
        camera_fb_t *frame = camera_capture();
        if (frame == NULL) break;
        int64_t timestamp = frame->timestamp.tv_sec * 1000000LL + frame->timestamp.tv_usec;
        camera_release(frame);
        if (timestamp >= settled_after) return true;
    }

    ESP_LOGW(TAG, "No stabilized frame during startup");
    return false;
}

esp_err_t camera_start(void)
{
    acquisition_id = 0;
    ESP_ERROR_CHECK(gpio_reset_pin(CAMERA_LED_PIN));
    ESP_ERROR_CHECK(gpio_set_direction(CAMERA_LED_PIN, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(CAMERA_LED_PIN, 1));

    camera_config_t config = {
        .pin_pwdn = CAM_PIN_PWDN,
        .pin_reset = CAM_PIN_RESET,
        .pin_xclk = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD,
        .pin_sccb_scl = CAM_PIN_SIOC,

        .pin_d0 = CAM_PIN_D0,
        .pin_d1 = CAM_PIN_D1,
        .pin_d2 = CAM_PIN_D2,
        .pin_d3 = CAM_PIN_D3,
        .pin_d4 = CAM_PIN_D4,
        .pin_d5 = CAM_PIN_D5,
        .pin_d6 = CAM_PIN_D6,
        .pin_d7 = CAM_PIN_D7,

        .pin_vsync = CAM_PIN_VSYNC,
        .pin_href = CAM_PIN_HREF,
        .pin_pclk = CAM_PIN_PCLK,

        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,

        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = CAMERA_FRAME_SIZE,
        .jpeg_quality = CAMERA_JPEG_QUALITY,
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST
    };

    camera_mutex = xSemaphoreCreateMutex();
    if (camera_mutex == NULL) return ESP_ERR_NO_MEM;

    esp_err_t err = esp_camera_init(&config);

    if (err != ESP_OK) {
        vSemaphoreDelete(camera_mutex);
        camera_mutex = NULL;
        ESP_LOGE(TAG, "Initialization failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    sensor_t *sensor = esp_camera_sensor_get();

    if (sensor == NULL) {
        ESP_LOGE(TAG, "Camera sensor interface is unavailable");
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_camera_deinit());
        vSemaphoreDelete(camera_mutex);
        camera_mutex = NULL;
        return ESP_ERR_INVALID_STATE;
    }

    int gain = -1;
    bool configured = configure_ov3660(sensor, &gain);
    bool stabilized = stabilize_camera();
    if (configured && stabilized) {
        acquisition_id = identify_acquisition(sensor, (unsigned)gain);
    } else {
        ESP_LOGW(TAG, "Calibration unavailable for this startup");
    }

    const camera_status_t *s = &sensor->status;
    ESP_LOGI(TAG, "PID 0x%04X, %ux%u, format=%d, JPEG quality=%u, XCLK=%d Hz",
             sensor->id.PID, resolution[s->framesize].width, resolution[s->framesize].height,
             sensor->pixformat, s->quality, sensor->xclk_freq_hz);
    ESP_LOGI(TAG, "AEC=%u AGC=%u AWB=%u AE compensation=%d brightness=%d contrast=%d saturation=%d sharpness=%d",
             s->aec, s->agc, s->awb, s->ae_level, s->brightness, s->contrast, s->saturation, s->sharpness);
    if (gain >= 0) {
        ESP_LOGI(TAG, "Gain ceiling %.2fx (raw 0x%03X), acquisition ID 0x%08" PRIx32,
                 gain / 16.0, (unsigned)gain, acquisition_id);
    }
    return ESP_OK;
}

uint32_t camera_acquisition_id(void)
{
    return acquisition_id;
}

camera_fb_t *camera_capture(void)
{
    return camera_capture_wait(portMAX_DELAY);
}

static void (*frame_observer)(const camera_fb_t *);

camera_fb_t *camera_capture_wait(TickType_t wait)
{
    if (xSemaphoreTake(camera_mutex, wait) != pdTRUE) return NULL;
    camera_fb_t *frame = esp_camera_fb_get();
    if (frame == NULL) xSemaphoreGive(camera_mutex);
    else {
        void (*observer)(const camera_fb_t *) = __atomic_load_n(&frame_observer, __ATOMIC_ACQUIRE);
        if (observer) observer(frame);
    }
    return frame;
}

void camera_observe_frames(void (*observer)(const camera_fb_t *))
{
    __atomic_store_n(&frame_observer, observer, __ATOMIC_RELEASE);
}

void camera_release(camera_fb_t *frame)
{
    if (frame != NULL) {
        esp_camera_fb_return(frame);
        xSemaphoreGive(camera_mutex);
    }
}
