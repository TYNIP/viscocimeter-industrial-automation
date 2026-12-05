

#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include <stdlib.h>

#include "WebServer.h"
#include "Camera.h"
#include "ImageProcessing.h"
#include "roi_config.h"
#include "Vision.h"
#include "VisionCommunication.h"
#include "Wifi.h"

#include "img_converters.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_http_server.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "cJSON.h"

static const char *TAG = "WEB";

extern const char index_html_start[]
    asm("_binary_index_html_start");
extern const char vision_html_start[]
    asm("_binary_vision_html_start");



static esp_err_t page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");

    httpd_resp_set_hdr(
        req, "Cache-Control", "no-store"
    );

    return httpd_resp_send(
        req,
        req->user_ctx,
        HTTPD_RESP_USE_STRLEN
    );
}


static esp_err_t capture_jpeg(uint8_t **jpeg, size_t *capacity, size_t *length)
{
    camera_fb_t *frame = camera_capture();
    if (frame == NULL) return ESP_FAIL;

    if (frame->len == 0) {
        camera_release(frame);
        return ESP_FAIL;
    }

    // Own the JPEG bytes before returning the camera buffer to the driver.
    if (frame->len > *capacity) {
        free(*jpeg);
        *jpeg = heap_caps_malloc(frame->len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (*jpeg == NULL) {
            camera_release(frame);
            return ESP_ERR_NO_MEM;
        }
        *capacity = frame->len;
    }
    *length = frame->len;
    memcpy(*jpeg, frame->buf, *length);
    camera_release(frame);
    return ESP_OK;
}


static esp_err_t capture_handler(httpd_req_t *req)
{
    uint8_t *jpeg = NULL;
    size_t capacity = 0;
    size_t length;

    if (capture_jpeg(&jpeg, &capacity, &length) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Camera capture failed");
    }

    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    esp_err_t result = httpd_resp_send(
        req, (const char *)jpeg, length);

    free(jpeg);
    return result;
}


static esp_err_t grayscale_handler(httpd_req_t *req)
{
    camera_fb_t *frame = camera_capture();

    if (frame == NULL) {
        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Capture failed"
        );
    }

    int64_t start = esp_timer_get_time();

    size_t width = frame->width;
    size_t height = frame->height;
    size_t pixels = width * height;

    uint8_t *image = image_to_rgb(frame);

    camera_release(frame);

    if (image == NULL) {
        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Decoding failed"
        );
    }

    image_to_grayscale(image, pixels);

    uint8_t *jpeg = NULL;
    size_t jpeg_size = 0;

    bool success = fmt2jpg(
        image,
        pixels,
        width,
        height,
        PIXFORMAT_GRAYSCALE,
        80,
        &jpeg,
        &jpeg_size
    );

    image_release(image);

    if (!success) {
        free(jpeg);
        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Encoding failed"
        );
    }

    ESP_LOGI(TAG, "Processing time: %.2f ms",
        (esp_timer_get_time() - start) / 1000.0);

    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    esp_err_t result = httpd_resp_send(
        req, (const char *)jpeg, jpeg_size
    );

    free(jpeg);

    return result;
}


static esp_err_t roi_handler(httpd_req_t *req)
{
    char query[32];
    char value[8];

    if (httpd_req_get_url_query_str(
            req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(
            query, "id", value, sizeof(value)) != ESP_OK) {

        return httpd_resp_send_err(
            req, HTTPD_400_BAD_REQUEST, "Missing ROI ID"
        );
    }

    char *end;
    long id = strtol(value, &end, 10);

    if (end == value || *end != '\0' ||
        id < 1 || id > ROI_COUNT) {

        return httpd_resp_send_err(
            req, HTTPD_400_BAD_REQUEST, "Invalid ROI ID"
        );
    }

    roi_t rois[ROI_COUNT];
    roi_get(rois);
    roi_t roi = rois[id - 1];

    camera_fb_t *frame = camera_capture();

    if (frame == NULL) {
        return httpd_resp_send_err(
            req, HTTPD_500_INTERNAL_SERVER_ERROR,
            "Capture failed"
        );
    }

    int64_t start = esp_timer_get_time();

    size_t width = frame->width;
    size_t height = frame->height;

    uint8_t *image = image_to_rgb(frame);

    camera_release(frame);

    if (image == NULL) {
        return httpd_resp_send_err(
            req, HTTPD_500_INTERNAL_SERVER_ERROR,
            "Decoding failed"
        );
    }

    image_to_grayscale(image, width * height);

    uint8_t *crop = image_crop(
        image, width, height, roi
    );

    image_release(image);

    if (crop == NULL) {
        return httpd_resp_send_err(
            req, HTTPD_500_INTERNAL_SERVER_ERROR,
            "ROI extraction failed"
        );
    }

    uint8_t *jpeg = NULL;
    size_t jpeg_size = 0;

    bool success = fmt2jpg(
        crop,
        roi.width * roi.height,
        roi.width,
        roi.height,
        PIXFORMAT_GRAYSCALE,
        80,
        &jpeg,
        &jpeg_size
    );

    image_release(crop);

    if (!success) {
        free(jpeg);

        return httpd_resp_send_err(
            req, HTTPD_500_INTERNAL_SERVER_ERROR,
            "Encoding failed"
        );
    }

    ESP_LOGI(TAG, "ROI %ld: %u x %u, %.2f ms",
        id,
        (unsigned)roi.width,
        (unsigned)roi.height,
        (esp_timer_get_time() - start) / 1000.0
    );

    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    esp_err_t result = httpd_resp_send(
        req, (const char *)jpeg, jpeg_size
    );

    free(jpeg);

    return result;
}



static esp_err_t stream_handler(httpd_req_t *req)
{
    static const char *boundary = "\r\n--frame\r\n";
    static const char *header =
        "Content-Type: image/jpeg\r\n"
        "Content-Length: %u\r\n\r\n";

    char part_header[96];

    esp_err_t result = httpd_resp_set_type(
        req, "multipart/x-mixed-replace;boundary=frame");

    if (result != ESP_OK) return result;

    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    ESP_LOGI(TAG, "Stream client connected");

    uint8_t *jpeg = NULL;
    size_t capacity = 0;

    while (result == ESP_OK) {
        size_t length;
        result = capture_jpeg(&jpeg, &capacity, &length);

        if (result != ESP_OK) {
            ESP_LOGE(TAG, "Frame capture failed");
            break;
        }

        int header_length = snprintf(
            part_header,
            sizeof(part_header),
            header,
            (unsigned)length);

        result = httpd_resp_send_chunk(
            req, boundary, strlen(boundary));

        if (result == ESP_OK) {
            result = httpd_resp_send_chunk(
                req, part_header, header_length);
        }

        if (result == ESP_OK) {
            result = httpd_resp_send_chunk(
                req, (const char *)jpeg, length);
        }
    }

    free(jpeg);
    ESP_LOGI(TAG, "Stream client disconnected");
    return result;
}


static esp_err_t calibrate_handler(httpd_req_t *req)
{
    if (!vision_configuration_begin(VISION_CONFIG_MUTATION))
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Central configuration authorization required");
    esp_err_t result = vision_calibrate();
    vision_configuration_finish(result == ESP_OK);
    if (result != ESP_OK) {
        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Calibration failed"
        );
    }

    return httpd_resp_sendstr(
        req, "Calibration successful"
    );
}


static esp_err_t detect_handler(httpd_req_t *req)
{
    static const char *const calibration_status[] = {
        [VISION_CALIBRATION_REQUIRED] = "required",
        [VISION_CALIBRATION_IN_PROGRESS] = "in-progress",
        [VISION_CALIBRATION_RESTORED] = "restored",
        [VISION_CALIBRATION_SAVED] = "saved"
    };
    vision_calibration_status_t status = vision_get_calibration_status();
    vision_result_t results[ROI_COUNT];

    esp_err_t err = vision_get_results(results);

    if (err != ESP_OK) {
        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Could not read detection results"
        );
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Calibration-Status", calibration_status[status]);
    httpd_resp_set_hdr(req, "X-Configuration-Authorized", vision_configuration_authorized() ? "1" : "0");

    // ROI saves and detection responses are handled by the same server task.
    roi_t rois[ROI_COUNT];
    roi_get(rois);
    char coordinates[ROI_COUNT * 16 + 1];
    size_t offset = 0;
    for (int i = 0; i < ROI_COUNT; i++) {
        roi_t roi = rois[i];
        int length = snprintf(coordinates + offset, sizeof(coordinates) - offset,
                              "%s%u,%u,%u,%u", i == 0 ? "" : ";",
                              (unsigned)roi.x, (unsigned)roi.y,
                              (unsigned)roi.width, (unsigned)roi.height);
        if (length < 0 || (size_t)length >= sizeof(coordinates) - offset) return ESP_FAIL;
        offset += length;
    }
    httpd_resp_set_hdr(req, "X-ROI-Coordinates", coordinates);

    char json[ROI_COUNT * 48 + 3] = "[";
    offset = 1;
    for (int i = 0; i < ROI_COUNT; i++) {
        int length = snprintf(
            json + offset, sizeof(json) - offset,
            "%s{\"id\":%d,\"state\":%d,\"score\":%.2f}",
            i == 0 ? "" : ",",
            i + 1,
            results[i].state,
            results[i].score
        );

        if (length < 0 || (size_t)length >= sizeof(json) - offset - 1) return ESP_FAIL;
        offset += length;
    }
    strcpy(json + offset, "]");
    return httpd_resp_sendstr(req, json);
}


static esp_err_t send_rois(
    httpd_req_t *req,
    bool saved)
{
    char response[512];
    roi_t rois[ROI_COUNT];
    roi_get(rois);

    int length = snprintf(
        response,
        sizeof(response),
        "{\"saved\":%s,\"rois\":[",
        saved ? "true" : "false"
    );

    for (int i = 0; i < ROI_COUNT; i++) {

        roi_t roi = rois[i];

        if (length < 0 ||
            length >= sizeof(response)) {
            return ESP_FAIL;
        }

        int written = snprintf(
            response + length,
            sizeof(response) - length,
            "%s{\"x\":%u,\"y\":%u,"
            "\"width\":%u,\"height\":%u}",
            i == 0 ? "" : ",",
            (unsigned)roi.x,
            (unsigned)roi.y,
            (unsigned)roi.width,
            (unsigned)roi.height
        );

        if (written < 0 ||
            written >= sizeof(response) - length) {
            return ESP_FAIL;
        }

        length += written;
    }

    if (length + 3 > sizeof(response)) {
        return ESP_FAIL;
    }

    strcpy(response + length, "]}");

    httpd_resp_set_type(
        req, "application/json"
    );

    httpd_resp_set_hdr(
        req, "Cache-Control", "no-store"
    );

    return httpd_resp_sendstr(req, response);
}


static esp_err_t get_rois_handler(httpd_req_t *req)
{
    return send_rois(req, false);
}


static bool read_roi_value(
    cJSON *object,
    const char *key,
    size_t *value)
{
    cJSON *item = cJSON_GetObjectItemCaseSensitive(
        object, key
    );

    if (!cJSON_IsNumber(item)) return false;

    double number = item->valuedouble;

    if (!(number >= 0 && number <= ROI_IMAGE_WIDTH)) {
        return false;
    }

    if (number != (size_t)number) {
        return false;
    }

    *value = (size_t)number;

    return true;
}


static esp_err_t save_rois_handler(httpd_req_t *req)
{
    char body[1024];

    if (req->content_len == 0 ||
        req->content_len >= sizeof(body)) {

        return httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Invalid request size"
        );
    }

    size_t received = 0;

    while (received < req->content_len) {

        int length = httpd_req_recv(
            req,
            body + received,
            req->content_len - received
        );

        if (length <= 0) {
            return ESP_FAIL;
        }

        received += length;
    }

    body[received] = '\0';

    cJSON *root = cJSON_ParseWithOpts(
        body, NULL, true
    );

    if (root == NULL) {
        return httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Invalid JSON"
        );
    }

    cJSON *array = cJSON_GetObjectItemCaseSensitive(
        root, "rois"
    );

    roi_t rois[ROI_COUNT];

    bool valid =
        cJSON_IsArray(array) &&
        cJSON_GetArraySize(array) == ROI_COUNT;

    for (int i = 0; valid && i < ROI_COUNT; i++) {

        cJSON *item = cJSON_GetArrayItem(array, i);

        valid =
            cJSON_IsObject(item) &&
            read_roi_value(item, "x", &rois[i].x) &&
            read_roi_value(item, "y", &rois[i].y) &&
            read_roi_value(item, "width",
                           &rois[i].width) &&
            read_roi_value(item, "height",
                           &rois[i].height) &&
            roi_is_valid(rois[i], ROI_IMAGE_WIDTH, ROI_IMAGE_HEIGHT);
    }

    cJSON_Delete(root);

    if (!valid) {
        return httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Invalid ROI configuration"
        );
    }

    if (!vision_configuration_begin(VISION_CONFIG_MUTATION))
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Central configuration authorization required");
    esp_err_t err = vision_save_rois(rois);
    vision_configuration_finish(err == ESP_OK);

    if (err != ESP_OK) {

        ESP_LOGE(TAG, "ROI save failed: %s",
                 esp_err_to_name(err));

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Could not save configuration"
        );
    }

    return send_rois(req, true);
}




static bool socket_ipv4(int fd, bool local, uint32_t *ip)
{
    struct sockaddr_storage address;
    socklen_t size = sizeof(address);
    int result = local ? getsockname(fd, (struct sockaddr *)&address, &size) :
                         getpeername(fd, (struct sockaddr *)&address, &size);
    if (result != 0) return false;
    if (address.ss_family == AF_INET) {
        *ip = ((const struct sockaddr_in *)&address)->sin_addr.s_addr;
        return true;
    }
#if LWIP_IPV6
    if (address.ss_family == AF_INET6) {
        const struct in6_addr *ipv6 = &((const struct sockaddr_in6 *)&address)->sin6_addr;
        if (IN6_IS_ADDR_V4MAPPED(ipv6)) {
            memcpy(ip, (const uint8_t *)ipv6 + 12, sizeof(*ip));
            return true;
        }
    }
#endif
    return false;
}

static esp_err_t open_softap_session(httpd_handle_t server, int fd)
{
    esp_netif_t *ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    esp_netif_ip_info_t info;
    uint32_t local, remote;
    if (!ap || esp_netif_get_ip_info(ap, &info) != ESP_OK || !info.ip.addr || !info.netmask.addr ||
        !socket_ipv4(fd, true, &local) || local != info.ip.addr ||
        !socket_ipv4(fd, false, &remote) || ((remote ^ local) & info.netmask.addr) != 0) return ESP_FAIL;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 1, 0)
    return ESP_OK; // Accepted sockets inherit the SoftAP listener binding.
#else
    struct ifreq interface = {0};
    if (esp_netif_get_netif_impl_name(ap, interface.ifr_name) != ESP_OK) return ESP_FAIL;
    return setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, &interface, sizeof(interface)) == 0 ? ESP_OK : ESP_FAIL;
#endif
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 1, 0)
extern const char network_html_start[] asm("_binary_network_html_start");

static bool header_equals(httpd_req_t *req, const char *name, const char *expected)
{
    char value[64];
    return httpd_req_get_hdr_value_str(req, name, value, sizeof(value)) == ESP_OK &&
           strcasecmp(value, expected) == 0;
}

static bool network_access(httpd_req_t *req)
{
    return open_softap_session(req->handle, httpd_req_to_sockfd(req)) == ESP_OK &&
           (header_equals(req, "Host", "192.168.4.1") || header_equals(req, "Host", "192.168.4.1:80"));
}

static esp_err_t network_page(httpd_req_t *req)
{
    if (!network_access(req)) return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Use the local access point");
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Frame-Options", "DENY");
    return httpd_resp_send(req, network_html_start, HTTPD_RESP_USE_STRLEN);
}

static const char *network_error(wifi_network_error_t error)
{
    switch (error) {
    case WIFI_NETWORK_AUTH: return "Authentication or key negotiation failed.";
    case WIFI_NETWORK_AUTH_EXPIRED: return "Authentication expired before association. Check signal and router settings.";
    case WIFI_NETWORK_SCAN_STALE: return "Scan results expired. Scan again before connecting.";
    case WIFI_NETWORK_CHANNEL: return "Channel coordination is unavailable. Select a network on the current machine channel.";
    case WIFI_NETWORK_SECURITY: return "This network uses unsupported security.";
    case WIFI_NETWORK_SUBNET: return "The external network overlaps the local access point subnet.";
    case WIFI_NETWORK_DHCP: return "The external network did not provide a usable IP address.";
    case WIFI_NETWORK_UNAVAILABLE: return "The selected network is unavailable on the machine channel.";
    case WIFI_NETWORK_FAILED: return "Connection failed or the router was lost.";
    case WIFI_NETWORK_ASSOC_TIMEOUT: return "Wi-Fi association timed out.";
    case WIFI_NETWORK_BSSID: return "Associated with an unexpected access point.";
    case WIFI_NETWORK_RECOVERY: return "Could not recover the radio. Restart the camera before trying again.";
    default: return "";
    }
}

static const char *security_name(wifi_security_t security)
{
    if (security == WIFI_SECURITY_WPA3_ENTERPRISE) return "WPA3-Enterprise";
    static const char *const names[] = {
        "Other", "Open", "WEP", "WPA-Personal", "WPA/WPA2-Personal",
        "Enhanced Open (OWE)", "WAPI-Personal", "Enterprise",
        "WPA2-Personal", "WPA3-Personal", "WPA2/WPA3-Personal",
    };
    return names[security];
}

// Preserve printable UTF-8 for display. Association uses the original bytes from the scan.
static void display_ssid(char output[WIFI_SSID_LIMIT + 1], const char *input)
{
    size_t remaining = strnlen(input, WIFI_SSID_LIMIT);
    const unsigned char *bytes = (const unsigned char *)input;
    while (remaining) {
        unsigned first = *bytes;
        size_t width = first < 128 ? 1 : first >= 0xc2 && first <= 0xdf ? 2 :
                       first >= 0xe0 && first <= 0xef ? 3 : first >= 0xf0 && first <= 0xf4 ? 4 : 0;
        bool valid = width > 0 && width <= remaining;
        for (size_t i = 1; valid && i < width; i++) valid = (bytes[i] & 0xc0) == 0x80;
        if (valid && width >= 3) {
            valid = !(first == 0xe0 && bytes[1] < 0xa0) && !(first == 0xed && bytes[1] >= 0xa0) &&
                    !(first == 0xf0 && bytes[1] < 0x90) && !(first == 0xf4 && bytes[1] >= 0x90);
        }
        if (!valid || first < 32 || first == 127) {
            *output++ = '?';
            width = 1;
        } else {
            memcpy(output, bytes, width);
            output += width;
        }
        bytes += width;
        remaining -= width;
    }
    *output = '\0';
}

static void network_json_headers(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
}

static const char *profile_message(wifi_profile_result_t result)
{
    switch (result) {
    case WIFI_PROFILE_SAVED: return "Network saved.";
    case WIFI_PROFILE_UPDATED: return "Saved network updated.";
    case WIFI_PROFILE_FORGOTTEN: return "Network forgotten.";
    case WIFI_PROFILE_PREFERENCE: return "Automatic connection preference saved.";
    case WIFI_PROFILE_FULL: return "Saved Networks is full. Forget a profile to save this network.";
    case WIFI_PROFILE_SAVE_FAILED: return "The profile could not be saved.";
    case WIFI_PROFILE_STORAGE_FAILED: return "Saved network storage operation failed.";
    default: return "";
    }
}

enum { OP_ID_LENGTH = 24 };
static const char *const operation_types[] = {
    "scan", "connect", "disconnect", "profile_connect", "forget", "preferences"
};

static void print_operation_id(char out[OP_ID_LENGTH + 1], uint64_t boot, uint32_t serial)
{
    snprintf(out, OP_ID_LENGTH + 1, "%016" PRIx64 "%08" PRIx32, boot, serial);
}

static bool parse_operation_id(const cJSON *item, uint64_t *boot, uint32_t *serial)
{
    if (!cJSON_IsString(item) || strlen(item->valuestring) != OP_ID_LENGTH) return false;
    uint64_t values[2] = {0};
    for (unsigned i = 0; i < OP_ID_LENGTH; ++i) {
        const char c = item->valuestring[i];
        unsigned digit = c >= '0' && c <= '9' ? c - '0' :
                         c >= 'a' && c <= 'f' ? c - 'a' + 10 : 16;
        if (digit == 16) return false;
        const unsigned word = i >= 16;
        values[word] = (values[word] << 4) | digit;
    }
    *boot = values[0];
    *serial = (uint32_t)values[1];
    return *boot && *serial;
}

static bool add_operation(cJSON *root, const char *key, uint64_t boot, const wifi_operation_view_t *view)
{
    if (!view->serial) return cJSON_AddNullToObject(root, key) != NULL;
    char id[OP_ID_LENGTH + 1], ssid[WIFI_SSID_LIMIT + 1];
    print_operation_id(id, boot, view->serial);
    display_ssid(ssid, view->ssid);
    cJSON *entry = cJSON_AddObjectToObject(root, key);
    return entry && cJSON_AddStringToObject(entry, "id", id) &&
           cJSON_AddStringToObject(entry, "type", operation_types[view->type]) &&
           cJSON_AddStringToObject(entry, "state", view->state) &&
           cJSON_AddBoolToObject(entry, "terminal", view->terminal) &&
           cJSON_AddBoolToObject(entry, "ip_ready", view->ip_ready) &&
           cJSON_AddBoolToObject(entry, "profile_failed", view->profile_failed) &&
           cJSON_AddStringToObject(entry, "ssid", ssid) &&
           cJSON_AddNumberToObject(entry, "target_channel", view->target) &&
           (view->error ? cJSON_AddStringToObject(entry, "error_code", view->error) :
                          cJSON_AddNullToObject(entry, "error_code"));
}

static esp_err_t network_status_handler(httpd_req_t *req)
{
    if (!network_access(req)) return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Use the local access point");
    static const char *const scan_names[] = { "idle", "scanning", "ready", "failed", "busy" };
    wifi_status_t status = wifi_get_status();
    const char *connection = status.sta_has_ip ? "connected" : status.sta_associated ? "obtaining_ip" :
                             status.sta_changing || (status.sta_requested && status.error == WIFI_NETWORK_OK) ?
                             "connecting" : "offline";
    char ssid[WIFI_SSID_LIMIT + 1];
    display_ssid(ssid, status.sta_ssid);
    esp_ip4_addr_t ip = { .addr = status.sta_ip };
    char ip_text[16] = "";
    if (ip.addr) snprintf(ip_text, sizeof(ip_text), IPSTR, IP2STR(&ip));

    const wifi_operations_t operations = wifi_operations_get();
    char next_operation_id[OP_ID_LENGTH + 1];
    print_operation_id(next_operation_id, operations.boot, operations.next);
    const uint8_t central_channel = vision_network_central_channel();
    cJSON *root = cJSON_CreateObject();
    bool valid = root && add_operation(root, "operation", operations.boot, &operations.operation) &&
                 add_operation(root, "recent_operation", operations.boot, &operations.recent) &&
                 (operations.boot && operations.next ?
                  cJSON_AddStringToObject(root, "next_operation_id", next_operation_id) :
                  cJSON_AddNullToObject(root, "next_operation_id")) &&
                 (central_channel ? cJSON_AddNumberToObject(root, "central_channel", central_channel) :
                                    cJSON_AddNullToObject(root, "central_channel")) &&
                 cJSON_AddBoolToObject(root, "synchronized", central_channel && central_channel == status.channel) &&
                 cJSON_AddStringToObject(root, "connection", connection) &&
                 cJSON_AddStringToObject(root, "scan", scan_names[status.scan]) &&
                 cJSON_AddStringToObject(root, "error", network_error(status.error)) &&
                 cJSON_AddStringToObject(root, "ssid", ssid) && cJSON_AddStringToObject(root, "ip", ip_text) &&
                 cJSON_AddNumberToObject(root, "machine_channel", status.machine_channel) &&
                 cJSON_AddNumberToObject(root, "channel", status.channel) &&
                 cJSON_AddBoolToObject(root, "softap", status.softap_available) &&
                 cJSON_AddBoolToObject(root, "provisioning", status.provisioning_available) &&
                 cJSON_AddBoolToObject(root, "authorized", wifi_configuration_available()) &&
                 cJSON_AddBoolToObject(root, "requested", status.sta_requested) &&
                 cJSON_AddBoolToObject(root, "changing", status.sta_changing) &&
                 cJSON_AddBoolToObject(root, "associated", status.sta_associated) &&
                 cJSON_AddBoolToObject(root, "internet_verified", status.internet_verified) &&
                 cJSON_AddStringToObject(root, "internet_state", status.internet_state) &&
                 cJSON_AddBoolToObject(root, "automatic_active", vision_network_automatic_active()) &&
                 cJSON_AddStringToObject(root, "automatic_state", status.automatic_state) &&
                 cJSON_AddNumberToObject(root, "automatic_target", status.automatic_target) &&
                 cJSON_AddBoolToObject(root, "profiles_available", status.profiles_available) &&
                 cJSON_AddBoolToObject(root, "profiles_busy", status.profiles_busy) &&
                 cJSON_AddNumberToObject(root, "profiles_revision", status.profiles_revision) &&
                 cJSON_AddStringToObject(root, "profile_message", profile_message(status.profile_result)) &&
                 cJSON_AddBoolToObject(root, "profile_error", status.profile_result >= WIFI_PROFILE_FULL);
    if (valid && status.sta_rssi) valid = cJSON_AddNumberToObject(root, "rssi", status.sta_rssi) != NULL;
    char *response = valid ? cJSON_PrintUnformatted(root) : NULL;
    cJSON_Delete(root);
    if (!response) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not read status");
    network_json_headers(req);
    esp_err_t err = httpd_resp_sendstr(req, response);
    cJSON_free(response);
    return err;
}

static esp_err_t network_profiles_handler(httpd_req_t *req)
{
    if (!network_access(req)) return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Use the local access point");
    wifi_profile_info_t profiles[WIFI_PROFILE_LIMIT];
    bool automatic;
    uint32_t last;
    size_t count = wifi_get_profiles(profiles, &automatic, &last);
    uint32_t active = wifi_get_status().active_profile;
    cJSON *root = cJSON_CreateObject();
    cJSON *rows = root ? cJSON_AddArrayToObject(root, "profiles") : NULL;
    bool valid = rows && cJSON_AddBoolToObject(root, "automatic", automatic) &&
                 cJSON_AddNumberToObject(root, "limit", WIFI_PROFILE_LIMIT);
    for (size_t i = 0; valid && i < count; i++) {
        char ssid[WIFI_SSID_LIMIT + 1];
        display_ssid(ssid, profiles[i].ssid);
        cJSON *row = cJSON_CreateObject();
        if (!row || !cJSON_AddItemToArray(rows, row)) {
            cJSON_Delete(row);
            valid = false;
            break;
        }
        valid = cJSON_AddNumberToObject(row, "id", profiles[i].id) &&
                cJSON_AddStringToObject(row, "ssid", ssid) &&
                cJSON_AddStringToObject(row, "security", security_name(profiles[i].security)) &&
                cJSON_AddBoolToObject(row, "active", profiles[i].id == active) &&
                cJSON_AddBoolToObject(row, "last", profiles[i].id == last);
    }
    char *response = valid ? cJSON_PrintUnformatted(root) : NULL;
    cJSON_Delete(root);
    if (!response) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not list profiles");
    network_json_headers(req);
    esp_err_t err = httpd_resp_sendstr(req, response);
    cJSON_free(response);
    return err;
}

static esp_err_t network_results_handler(httpd_req_t *req)
{
    if (!network_access(req)) return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Use the local access point");
    wifi_network_t results[WIFI_NETWORK_LIMIT];
    size_t count = wifi_get_scan_results(results);
    network_json_headers(req);
    if (httpd_resp_sendstr_chunk(req, "{\"networks\":[") != ESP_OK) return ESP_FAIL;
    for (size_t i = 0; i < count; i++) {
        const wifi_network_t *result = &results[i];
        char ssid[WIFI_SSID_LIMIT + 1], bssid[18];
        display_ssid(ssid, result->ssid);
        snprintf(bssid, sizeof(bssid), "%02x:%02x:%02x:%02x:%02x:%02x",
                 result->bssid[0], result->bssid[1], result->bssid[2],
                 result->bssid[3], result->bssid[4], result->bssid[5]);
        cJSON *row = cJSON_CreateObject();
        const bool enterprise = wifi_security_enterprise(result->security);
        bool supported = wifi_security_supported(result->security);
#if CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT
        supported = supported || enterprise;
#endif
        const bool channel_allowed = vision_network_channel_allowed(result->channel);
        bool valid = row && cJSON_AddStringToObject(row, "ssid", ssid) &&
                     cJSON_AddStringToObject(row, "bssid", bssid) &&
                     cJSON_AddNumberToObject(row, "channel", result->channel) &&
                     cJSON_AddNumberToObject(row, "rssi", result->rssi) &&
                     cJSON_AddStringToObject(row, "security", security_name(result->security)) &&
                     cJSON_AddBoolToObject(row, "supported", supported) &&
                     cJSON_AddBoolToObject(row, "channel_allowed", channel_allowed) &&
                     cJSON_AddBoolToObject(row, "enterprise", enterprise) &&
                     cJSON_AddBoolToObject(row, "password_required", !enterprise && wifi_security_needs_password(result->security)) &&
                     cJSON_AddNumberToObject(row, "password_min", result->security == WIFI_SECURITY_WEP ? 5 : 8) &&
                     cJSON_AddBoolToObject(row, "compatible", supported && channel_allowed) &&
                     cJSON_AddBoolToObject(row, "hidden", !result->ssid[0]);
        char *response = valid ? cJSON_PrintUnformatted(row) : NULL;
        cJSON_Delete(row);
        if (!response) return ESP_FAIL;
        esp_err_t err = i ? httpd_resp_sendstr_chunk(req, ",") : ESP_OK;
        if (err == ESP_OK) err = httpd_resp_sendstr_chunk(req, response);
        cJSON_free(response);
        if (err != ESP_OK) return err;
    }
    if (httpd_resp_sendstr_chunk(req, "]}") != ESP_OK) return ESP_FAIL;
    return httpd_resp_sendstr_chunk(req, NULL);
}

static cJSON *read_network_json(httpd_req_t *req)
{
    char small[768];
    const size_t length = req->content_len;
    if (!length || (length >= sizeof(small) &&
        ((intptr_t)req->user_ctx != WIFI_OP_CONNECT || length > 30000))) return NULL;
    char *body = length < sizeof(small) ? small : malloc(length + 1);
    if (!body) return NULL;
    for (size_t received = 0; received < length;) {
        int n = httpd_req_recv(req, body + received, length - received);
        if (n <= 0) {
            explicit_bzero(body, length + 1);
            if (body != small) free(body);
            return NULL;
        }
        received += n;
    }
    body[length] = '\0';
    bool valid = memchr(body, '\0', length) == NULL, quoted = false;
    unsigned depth = 0;
    for (size_t i = 0; i < length && valid; i++) {
        if (quoted && body[i] == '\\' && i + 1 < length) {
            // cJSON exposes NUL-terminated strings. Reject escaped NUL before parsing.
            if (length - i >= 6 && memcmp(body + i + 1, "u0000", 5) == 0) valid = false;
            i++;
        } else if (body[i] == '"') quoted = !quoted;
        else if (quoted) valid = (unsigned char)body[i] >= 32;
        else if (body[i] == '{') valid = ++depth == 1;
        else if (body[i] == '}') valid = depth > 0 && --depth == 0;
        else if (body[i] == '[') valid = false; // All provisioning requests are flat objects.
    }
    cJSON *json = valid ? cJSON_ParseWithLengthOpts(body, length + 1, NULL, true) : NULL;
    explicit_bzero(body, length + 1);
    if (body != small) free(body);
    return json;
}

static bool read_bssid(const cJSON *value, uint8_t bssid[6])
{
    if (!cJSON_IsString(value) || strlen(value->valuestring) != 17) return false;
    const char *input = value->valuestring;
    for (int i = 0; i < 6; i++) {
        if (i && input[i * 3 - 1] != ':') return false;
        char pair[] = {input[i * 3], input[i * 3 + 1], '\0'};
        if (strspn(pair, "0123456789abcdefABCDEF") != 2) return false;
        bssid[i] = strtoul(pair, NULL, 16);
    }
    return true;
}

static uint32_t read_profile_id(const cJSON *value)
{
    if (!cJSON_IsNumber(value) || !(value->valuedouble >= 1 && value->valuedouble <= UINT32_MAX)) return 0;
    uint32_t id = value->valuedouble;
    return value->valuedouble == id ? id : 0;
}

static bool parse_operation(const cJSON *json, wifi_operation_request_t *request,
                            uint64_t *boot, uint32_t *serial)
{
    // Presence masks also reject duplicate keys, including duplicate operation IDs.
    enum { ID = 1, BSSID = 2, PASSWORD = 4, SSID = 8, REMEMBER = 16, CONFIRM = 32, PROFILE = 64, AUTO = 128,
           EAP = 256, INNER = 512, IDENTITY = 1024, USERNAME = 2048, EAP_PASSWORD = 4096, SERVER = 8192,
           CA = 16384, CLIENT = 32768, KEY = 65536, CLOCK = 131072 };
    const unsigned required[] = { ID | CONFIRM, ID | BSSID, ID, ID | PROFILE, ID | PROFILE, ID | AUTO };
    if (!cJSON_IsObject(json) || (unsigned)request->type >= sizeof(required) / sizeof(*required)) return false;
    unsigned seen = 0, allow = required[request->type];
    if (request->type == WIFI_OP_CONNECT) {
        allow |= SSID | REMEMBER | PASSWORD;
        if (request->enterprise)
            allow |= EAP | INNER | IDENTITY | USERNAME | EAP_PASSWORD | SERVER | CA | CLIENT | KEY | CLOCK;
    }
    const cJSON *item;
    cJSON_ArrayForEach(item, json) {
        unsigned field;
        const char *key = item->string;
        if (!strcmp(key, "operation_id")) {
            field = ID;
            if (!parse_operation_id(item, boot, serial)) return false;
        } else if (!strcmp(key, "bssid")) {
            field = BSSID;
            if (!read_bssid(item, request->bssid)) return false;
        } else if (!strcmp(key, "password") || !strcmp(key, "ssid")) {
            field = !strcmp(key, "password") ? PASSWORD : SSID;
            if (!cJSON_IsString(item)) return false;
            const size_t length = strlen(item->valuestring);
            if (field == PASSWORD) {
                if (length > WIFI_PASSWORD_LIMIT) return false;
                memcpy(request->password, item->valuestring, length);
            } else {
                if (!length || length > WIFI_SSID_LIMIT) return false;
                memcpy(request->ssid, item->valuestring, length);
            }
        } else if (!strcmp(key, "remember") || !strcmp(key, "automatic")) {
            field = !strcmp(key, "remember") ? REMEMBER : AUTO;
            if (!cJSON_IsBool(item)) return false;
            request->option = cJSON_IsTrue(item);
        } else if (!strcmp(key, "confirm")) {
            field = CONFIRM;
            if (!cJSON_IsTrue(item)) return false;
        } else if (!strcmp(key, "id")) {
            field = PROFILE;
            request->profile_id = read_profile_id(item);
            if (!request->profile_id) return false;
        } else if (request->enterprise && !strcmp(key, "clock_seconds")) {
            field = CLOCK;
            if (!cJSON_IsNumber(item) || !(item->valuedouble > 0 && item->valuedouble <= UINT32_MAX)) return false;
            request->enterprise->clock_seconds = (uint32_t)item->valuedouble;
            if (item->valuedouble != request->enterprise->clock_seconds) return false;
        } else if (request->enterprise && cJSON_IsString(item)) {
            wifi_enterprise_t *eap = request->enterprise;
            const char *value = item->valuestring;
            char *buffer = NULL;
            size_t capacity = 0;
            if (!strcmp(key, "eap")) {
                field = EAP;
                if (!strcmp(value, "peap")) eap->method = WIFI_EAP_PEAP;
                else if (!strcmp(value, "ttls")) eap->method = WIFI_EAP_TTLS;
                else if (!strcmp(value, "tls")) eap->method = WIFI_EAP_TLS;
                else return false;
            } else if (!strcmp(key, "inner")) {
                field = INNER;
                if (!strcmp(value, "mschapv2")) eap->inner = WIFI_EAP_MSCHAPV2;
                else if (!strcmp(value, "mschap")) eap->inner = WIFI_EAP_MSCHAP;
                else if (!strcmp(value, "pap")) eap->inner = WIFI_EAP_PAP;
                else if (!strcmp(value, "chap")) eap->inner = WIFI_EAP_CHAP;
                else return false;
            } else if (!strcmp(key, "identity")) {
                field = IDENTITY; buffer = eap->identity; capacity = sizeof(eap->identity);
            } else if (!strcmp(key, "username")) {
                field = USERNAME; buffer = eap->username; capacity = sizeof(eap->username);
            } else if (!strcmp(key, "eap_password")) {
                field = EAP_PASSWORD; buffer = eap->password; capacity = sizeof(eap->password);
            } else if (!strcmp(key, "server_name")) {
                field = SERVER; buffer = eap->server; capacity = sizeof(eap->server);
            } else if (!strcmp(key, "ca")) {
                field = CA; buffer = eap->ca; capacity = sizeof(eap->ca);
            } else if (!strcmp(key, "client_certificate")) {
                field = CLIENT; buffer = eap->certificate; capacity = sizeof(eap->certificate);
            } else if (!strcmp(key, "private_key")) {
                field = KEY; buffer = eap->key; capacity = sizeof(eap->key);
            } else return false;
            if (buffer) {
                const size_t length = strlen(value);
                if (!length || length >= capacity) return false;
                memcpy(buffer, value, length + 1);
            }
        } else return false;
        if ((seen & field) || !(allow & field)) return false;
        seen |= field;
    }
    if (request->enterprise && (!(seen & EAP) || (seen & PASSWORD) || request->option ||
                                !wifi_enterprise_valid(request->enterprise))) return false;
    return (seen & required[request->type]) == required[request->type];
}

static void release_network_operation(void *arg)
{
    // HTTPD processes queued control work on the server task after the URI handler returns.
    wifi_operation_release((uint32_t)(uintptr_t)arg, true);
}

static esp_err_t network_reply(httpd_req_t *req, const char *status, const char *message)
{
    httpd_resp_set_status(req, status);
    return httpd_resp_sendstr(req, message);
}

static esp_err_t network_change_handler(httpd_req_t *req)
{
    if (!network_access(req) ||
        !(header_equals(req, "Origin", "http://192.168.4.1") ||
          header_equals(req, "Origin", "http://192.168.4.1:80"))) {
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Use the local Network Settings page");
    }
    if (!header_equals(req, "Content-Type", "application/json") &&
        !header_equals(req, "Content-Type", "application/json; charset=utf-8")) {
        return network_reply(req, "415 Unsupported Media Type", "Expected application/json");
    }

    cJSON *json = read_network_json(req);
    wifi_operation_request_t request = { .type = (intptr_t)req->user_ctx };
    uint64_t boot = 0;
    uint32_t serial = 0;
    wifi_network_error_t error = WIFI_NETWORK_OK;
    const bool enterprise = request.type == WIFI_OP_CONNECT && cJSON_GetObjectItemCaseSensitive(json, "eap");
    if (enterprise) request.enterprise = calloc(1, sizeof(*request.enterprise));
    const bool valid = (!enterprise || request.enterprise) && parse_operation(json, &request, &boot, &serial);
    cJSON *item;
    cJSON_ArrayForEach(item, json) {
        if (cJSON_IsString(item)) explicit_bzero(item->valuestring, strlen(item->valuestring));
    }
    cJSON_Delete(json);
    const wifi_admission_t result = valid ? wifi_operation_admit(boot, serial, &request, &error) : WIFI_INVALID;
    if (request.enterprise) {
        explicit_bzero(request.enterprise, sizeof(*request.enterprise));
        free(request.enterprise);
    }
    explicit_bzero(&request, sizeof(request));

    switch (result) {
    case WIFI_INVALID:
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
            error == WIFI_NETWORK_OK ? "Invalid request or credentials." : network_error(error));
    case WIFI_UNAUTHORIZED:
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Nextion Configuration authorization is required");
    case WIFI_UNAVAILABLE:
        return network_reply(req, "503 Service Unavailable", "Local configuration service unavailable");
    case WIFI_BUSY:
        return network_reply(req, "409 Conflict", "Another configuration operation is in progress");
    case WIFI_STALE_ID:
        return network_reply(req, "409 Conflict", "Operation identifier expired or belongs to another boot. Refresh status.");
    case WIFI_ID_CONFLICT:
        return network_reply(req, "409 Conflict", "Operation identifier is already bound to a different request");
    case WIFI_ADMITTED: case WIFI_DUPLICATE:
        break;
    }

    const wifi_operations_t operations = wifi_operations_get();
    const wifi_operation_view_t *view = operations.operation.serial == serial ? &operations.operation : &operations.recent;
    if (view->serial != serial)
        return network_reply(req, "409 Conflict", "Operation status is no longer retained");
    if (result == WIFI_ADMITTED &&
        httpd_queue_work(req->handle, release_network_operation, (void *)(uintptr_t)serial) != ESP_OK) {
        wifi_operation_release(serial, false);
        return network_reply(req, "503 Service Unavailable", "Could not queue the operation for execution");
    }

    char id[OP_ID_LENGTH + 1], body[176];
    print_operation_id(id, boot, serial);
    snprintf(body, sizeof(body),
        "{\"accepted\":true,\"operation_id\":\"%s\",\"state\":\"%s\",\"terminal\":%s}",
        id, view->state, view->terminal ? "true" : "false");
    network_json_headers(req);
    return network_reply(req, result == WIFI_ADMITTED ? "202 Accepted" : "200 OK", body);
}
#endif

esp_err_t web_server_start(void)
{
    httpd_handle_t server = NULL;
    httpd_handle_t stream_server = NULL;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();

    config.server_port = 80;
    config.stack_size = 8192;
    config.max_uri_handlers = wifi_is_apsta() ? 19 : 12;
    if (wifi_is_apsta()) config.open_fn = open_softap_session;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 1, 0)
    struct ifreq interface = {0};
    if (wifi_is_apsta()) {
        esp_netif_t *ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
        if (!ap || esp_netif_get_netif_impl_name(ap, interface.ifr_name) != ESP_OK ||
            !interface.ifr_name[0]) return ESP_ERR_INVALID_STATE;
        config.if_name = &interface;
    }
#endif

    esp_err_t err = httpd_start(&server, &config);

    if (err != ESP_OK) return err;

    const httpd_uri_t routes[] = {
        {
            .uri = "/",
            .method = HTTP_GET,
            .handler = page_handler,
            .user_ctx = (void *)index_html_start
        },
        {
            .uri = "/vision",
            .method = HTTP_GET,
            .handler = page_handler,
            .user_ctx = (void *)vision_html_start
        },
        {
            .uri = "/capture",
            .method = HTTP_GET,
            .handler = capture_handler
        },
        {
            .uri = "/grayscale",
            .method = HTTP_GET,
            .handler = grayscale_handler
        },
        {
            .uri = "/roi",
            .method = HTTP_GET,
            .handler = roi_handler
        },
        {
            .uri = "/calibrate",
            .method = HTTP_POST,
            .handler = calibrate_handler
        },
        {
            .uri = "/detect",
            .method = HTTP_GET,
            .handler = detect_handler
        },
        {
            .uri = "/api/rois",
            .method = HTTP_GET,
            .handler = get_rois_handler
        },
        {
            .uri = "/api/rois",
            .method = HTTP_POST,
            .handler = save_rois_handler
        }
    };

    for (size_t i = 0;
         i < sizeof(routes) / sizeof(routes[0]);
         i++) {

        err = httpd_register_uri_handler(
            server, &routes[i]
        );

        if (err != ESP_OK) {
            httpd_stop(server);
            return err;
        }
    }

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 1, 0)
    if (wifi_is_apsta()) {
        const httpd_uri_t network_routes[] = {
            { .uri = "/network", .method = HTTP_GET, .handler = network_page },
            { .uri = "/api/network/status", .method = HTTP_GET, .handler = network_status_handler },
            { .uri = "/api/network/scan", .method = HTTP_GET, .handler = network_results_handler },
            { .uri = "/api/network/scan", .method = HTTP_POST, .handler = network_change_handler,
              .user_ctx = (void *)(intptr_t)WIFI_OP_SCAN },
            { .uri = "/api/network/connect", .method = HTTP_POST, .handler = network_change_handler,
              .user_ctx = (void *)(intptr_t)WIFI_OP_CONNECT },
            { .uri = "/api/network/disconnect", .method = HTTP_POST, .handler = network_change_handler,
              .user_ctx = (void *)(intptr_t)WIFI_OP_DISCONNECT },
            { .uri = "/api/network/profiles", .method = HTTP_GET, .handler = network_profiles_handler },
            { .uri = "/api/network/profiles/connect", .method = HTTP_POST, .handler = network_change_handler,
              .user_ctx = (void *)(intptr_t)WIFI_OP_PROFILE_CONNECT },
            { .uri = "/api/network/profiles/forget", .method = HTTP_POST, .handler = network_change_handler,
              .user_ctx = (void *)(intptr_t)WIFI_OP_FORGET },
            { .uri = "/api/network/preferences", .method = HTTP_POST, .handler = network_change_handler,
              .user_ctx = (void *)(intptr_t)WIFI_OP_AUTO },
        };
        for (size_t i = 0; i < sizeof(network_routes) / sizeof(network_routes[0]); i++) {
            err = httpd_register_uri_handler(server, &network_routes[i]);
            if (err != ESP_OK) {
                httpd_stop(server);
                return err;
            }
        }
    }
#endif

    httpd_config_t stream_config =
        HTTPD_DEFAULT_CONFIG();

    stream_config.server_port = 81;
    stream_config.ctrl_port = config.ctrl_port + 1;
    stream_config.stack_size = 8192;
    stream_config.open_fn = config.open_fn;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 1, 0)
    stream_config.if_name = config.if_name;
#endif

    err = httpd_start(
        &stream_server, &stream_config
    );

    if (err != ESP_OK) {
        httpd_stop(server);
        return err;
    }

    httpd_uri_t stream_uri = {
        .uri = "/stream",
        .method = HTTP_GET,
        .handler = stream_handler
    };

    err = httpd_register_uri_handler(
        stream_server, &stream_uri
    );

    if (err != ESP_OK) {
        httpd_stop(stream_server);
        httpd_stop(server);
        return err;
    }

    ESP_LOGI(TAG, "Camera web server started");

    return ESP_OK;
}
