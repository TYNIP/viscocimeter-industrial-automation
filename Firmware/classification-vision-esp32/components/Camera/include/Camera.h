
#pragma once

#include "esp_err.h"
#include "esp_camera.h"
#include "freertos/FreeRTOS.h"

// Initialize the camera
esp_err_t camera_start(void);

// Identify the verified acquisition settings. Zero means calibration is unavailable.
uint32_t camera_acquisition_id(void);

// Capture a frame and hold exclusive camera access until camera_release().
camera_fb_t *camera_capture(void);

// Limit the wait for the camera mutex. The driver bounds frame acquisition.
camera_fb_t *camera_capture_wait(TickType_t wait);

// Optional read-only observation under the existing capture lock immediately after acquisition, before decoding.
void camera_observe_frames(void (*observer)(const camera_fb_t *));

// Release the frame from the same task before doing network I/O.
void camera_release(camera_fb_t *frame);
