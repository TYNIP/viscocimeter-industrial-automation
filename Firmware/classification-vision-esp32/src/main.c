#include "esp_log.h"
#include "nvs_flash.h"

#include "Camera.h"
#include "CloudLink.h"
#include "Vision.h"
#include "VisionCommunication.h"
#include "Wifi.h"
#include "WebServer.h"

static const char *TAG = "VISION";

static void start_apsta_services(void)
{
    esp_err_t web_status = web_server_start();
    ESP_ERROR_CHECK_WITHOUT_ABORT(web_status);
    esp_err_t communication_status = vision_communication_start();
    ESP_ERROR_CHECK_WITHOUT_ABORT(communication_status);
    if (web_status == ESP_OK) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(wifi_start_external_sta());
        ESP_ERROR_CHECK_WITHOUT_ABORT(cloud_link_start());
    }
    ESP_LOGI(TAG, "System ready");
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting Classification Vision");

    ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_flash_init());
    ESP_ERROR_CHECK(camera_start());
    ESP_ERROR_CHECK_WITHOUT_ABORT(roi_load());
    ESP_ERROR_CHECK(vision_start());
    esp_err_t wifi_status = wifi_start();
    ESP_ERROR_CHECK_WITHOUT_ABORT(wifi_status);
    if (wifi_status == ESP_OK && wifi_is_apsta()) {
        wifi_on_ap_ready(start_apsta_services);
        return;
    }

    ESP_ERROR_CHECK_WITHOUT_ABORT(web_server_start());
    ESP_LOGI(TAG, "System ready");
}
