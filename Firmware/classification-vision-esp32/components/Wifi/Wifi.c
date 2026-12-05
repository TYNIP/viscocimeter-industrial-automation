#include "Wifi.h"
#include "VisionCommunication.h"
#include "config/wifi_config.h"

#include "esp_event.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "psa/crypto.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

#if WIFI_OPERATION_MODE == WIFI_OPERATION_AP
#define WIFI_NATIVE_MODE WIFI_MODE_AP
#define WIFI_MODE_NAME "Access Point"
#elif WIFI_OPERATION_MODE == WIFI_OPERATION_STA
#define WIFI_NATIVE_MODE WIFI_MODE_STA
#define WIFI_MODE_NAME "Station"
#elif WIFI_OPERATION_MODE == WIFI_OPERATION_APSTA
#define WIFI_NATIVE_MODE WIFI_MODE_APSTA
#define WIFI_MODE_NAME "APSTA"
#else
#error "Invalid WIFI_OPERATION_MODE"
#endif

#define WIFI_HAS_AP  (WIFI_OPERATION_MODE != WIFI_OPERATION_STA)
#define WIFI_HAS_STA (WIFI_OPERATION_MODE != WIFI_OPERATION_AP)
#define WIFI_STA_ONLY (WIFI_OPERATION_MODE == WIFI_OPERATION_STA)
#define WIFI_EXTERNAL_STA (WIFI_OPERATION_MODE == WIFI_OPERATION_APSTA && \
                           ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 1, 0))

#if WIFI_HAS_AP
#include "esp_wifi_ap_get_sta_list.h"

_Static_assert(sizeof(WIFI_AP_SSID) >= 2 && sizeof(WIFI_AP_SSID) <= 33,
               "AP SSID must contain 1 to 32 bytes");
_Static_assert(sizeof(WIFI_AP_PASSWORD) >= 9 && sizeof(WIFI_AP_PASSWORD) <= 64,
               "WPA2 passphrase must contain 8 to 63 bytes");
_Static_assert(WIFI_AP_CHANNEL >= 1 && WIFI_AP_CHANNEL <= 11,
               "AP channel must be between 1 and 11 with the default country setting");
_Static_assert(WIFI_AP_MAX_CONNECTIONS >= 1 && WIFI_AP_MAX_CONNECTIONS <= ESP_WIFI_MAX_CONN_NUM &&
               WIFI_AP_MAX_CONNECTIONS <= CONFIG_LWIP_DHCPS_MAX_STATION_NUM,
               "AP connection limit must fit the Wi-Fi driver and DHCP server");
#endif

static const char *TAG = "WIFI";
static portMUX_TYPE status_lock = portMUX_INITIALIZER_UNLOCKED;
static wifi_status_t status = { .machine_channel = WIFI_AP_CHANNEL };
static void (*ap_ready_callback)(void);

#if WIFI_EXTERNAL_STA
#include "esp_timer.h"

static int64_t internet_verified_at_us;
static const int64_t internet_verification_us = 90000000;
static const int64_t internet_refresh_us = 45000000;
static const int64_t internet_max_retry_us = 60000000;
static const int64_t internet_min_retry_us = 5000000;
static int64_t next_probe_us;
static int64_t probe_retry_us = 5000000;
static unsigned lease_generation;
static esp_timer_handle_t probe_timer;
#endif

wifi_status_t wifi_get_status(void)
{
    portENTER_CRITICAL(&status_lock);
    wifi_status_t snapshot = status;
#if WIFI_EXTERNAL_STA
    if (snapshot.internet_verified && esp_timer_get_time() - internet_verified_at_us >= internet_verification_us) {
        snapshot.internet_verified = false;
        snapshot.internet_state = "expired";
    }
#endif
    if (!snapshot.automatic_state) snapshot.automatic_state = "idle";
    if (!snapshot.sta_has_ip) snapshot.internet_state = "offline";
    else if (!snapshot.internet_state) snapshot.internet_state = "unverified";
    portEXIT_CRITICAL(&status_lock);
    return snapshot;
}

void wifi_on_ap_ready(void (*callback)(void))
{
    portENTER_CRITICAL(&status_lock);
    bool ready = status.softap_available;
    if (!ready) ap_ready_callback = callback;
    portEXIT_CRITICAL(&status_lock);
    if (ready) callback();
}

#if WIFI_HAS_AP
static uint8_t last_reported_channel = UINT8_MAX;
static uint8_t coordinated_channel = WIFI_AP_CHANNEL;

static bool check_channel(void)
{
    uint8_t primary = 0;
    wifi_second_chan_t secondary;
    bool compatible = esp_wifi_get_channel(&primary, &secondary) == ESP_OK && primary == coordinated_channel;
    portENTER_CRITICAL(&status_lock);
    bool changed = last_reported_channel != primary;
    last_reported_channel = primary;
    status.channel = primary;
    status.channel_compatible = compatible;
    if (!compatible) {
#if WIFI_EXTERNAL_STA
        if (status.sta_has_ip) ++lease_generation;
#endif
        status.sta_has_ip = false;
        status.sta_ip = 0;
        status.internet_verified = false;
        if (status.active_profile) {
            status.active_profile = 0;
            status.profiles_revision++;
        }
    }
    portEXIT_CRITICAL(&status_lock);
    if (changed && compatible) ESP_LOGI(TAG, "Radio channel %u", (unsigned)primary);
    if (changed && !compatible) ESP_LOGW(TAG, "Radio channel %u, required %u", (unsigned)primary, (unsigned)coordinated_channel);
    return compatible;
}
#endif

#if WIFI_EXTERNAL_STA
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT
#include "esp_eap_client.h"
#include <sys/time.h>
#include "mbedtls/pk.h"
#include "mbedtls/x509_crt.h"
#endif

#include "freertos/task.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "WifiProfiles.h"

ESP_EVENT_DEFINE_BASE(WIFI_EXTERNAL_EVENT);
enum { EXTERNAL_TIMER, EXTERNAL_SCAN, EXTERNAL_CHANGE, EXTERNAL_PROFILE_DONE, EXTERNAL_REVOKE, EXTERNAL_RADIO };
enum { US_PER_SECOND = 1000000, RETRY_LIMIT = 60, CONNECTION_TIMEOUT = 20, RECOVERY_ATTEMPTS = 5 };
typedef enum { IDLE, SCANNING, SCAN_STOPPING, CONNECTING, ASSOCIATED, ONLINE, DISCONNECTING, SUSPENDED } sta_state_t;
typedef enum { SURVEY_IDLE, SURVEY_SCANNING, SURVEY_STOPPING } survey_state_t;
typedef struct {
    char ssid[WIFI_SSID_LIMIT + 1];
    char password[WIFI_PASSWORD_LIMIT + 1];
    uint8_t bssid[6];
    bool bssid_set;
    bool hidden;
    bool remember;
    wifi_security_t security;
    uint32_t profile_id;
    wifi_enterprise_t *enterprise;
} credentials_t;

typedef enum { PROFILE_LOAD, PROFILE_SAVE, PROFILE_LAST, PROFILE_FORGET, PROFILE_AUTO } profile_operation_t;
typedef struct {
    profile_operation_t operation;
    uint32_t id, connection;
    bool enabled, stops_connection;
    wifi_profile_t profile;
} profile_job_t;
typedef struct {
    profile_operation_t operation;
    uint32_t id, connection;
    esp_err_t error;
    bool enabled, updated, stops_connection;
} profile_completion_t;

// External lifecycle state is written only by the default event loop.
static sta_state_t sta_state;
static esp_timer_handle_t sta_timer;
static int64_t deadline_us;
static bool recovering_channel;
static bool clients_notified;
static unsigned recovery_attempts;
static uint8_t selected_bssid[6];
static esp_netif_t *sta_netif;
static esp_netif_t *softap_netif;
static bool probe_running;
static credentials_t credentials;
static bool previously_online;
static bool applying_change;
static bool cancellation_requested;
static bool protected_wifi_busy;
static bool cancellation_posted;
static bool cancellation_delivered;
static bool auto_suppressed;
static bool radio_requested, radio_commit;
static uint8_t radio_target;
static int radio_result;
static int64_t radio_deadline;
static vision_configuration_operation_t protected_operation;
static wifi_network_error_t disconnect_error;
static survey_state_t survey;
// The HTTP task reserves this slot until the event loop finishes tearing down the old attempt.
static credentials_t pending_credentials;
static wifi_network_t scan_results[WIFI_NETWORK_LIMIT];
static size_t scan_count;
static int64_t scan_ready_at;
static const int64_t scan_freshness_us = 120000000;
static TaskHandle_t profile_task;
// One job is reserved until its completion is handled by the event loop.
static profile_job_t profile_job;
static uint32_t connection_tag;
static uint32_t requested_profile; // Published with sta_requested under status_lock.
static uint32_t automatic_profile;
static uint8_t automatic_hint[6];
static sta_state_t observed_sta;
static uint64_t operation_boot;
static uint32_t operation_serial;
static uint8_t operation_salt[16];
static struct {
    wifi_operation_view_t view;
    wifi_operation_request_t queued;
    uint8_t digest[32];
    int64_t expires;
    uint8_t profile_hint[6];
    bool live;
} operation;
static struct {
    wifi_operation_view_t view;
    uint8_t digest[32];
    int64_t expires;
} recent_operation;
static const int64_t terminal_retention_us = 300000000;
static uint32_t failed_ids[WIFI_PROFILE_LIMIT];
static uint32_t auth_failed_ids[WIFI_PROFILE_LIMIT];

_Static_assert(WIFI_STA_RETRY_SECONDS > 0 && WIFI_STA_RETRY_SECONDS <= RETRY_LIMIT, "Invalid STA retry interval");
_Static_assert(WIFI_DIAGNOSTIC_PORT > 0 && WIFI_DIAGNOSTIC_PORT <= 65535, "Invalid diagnostic port");

static void set_link_status(bool associated, uint32_t ip)
{
    portENTER_CRITICAL(&status_lock);
    status.sta_associated = associated;
    status.sta_has_ip = ip != 0;
    status.sta_ip = ip;
    if (!ip && status.active_profile) {
        status.active_profile = 0;
        status.profiles_revision++;
    }
    if (!associated) status.sta_rssi = 0;
    status.internet_verified = false;
    status.internet_state = NULL;
    if (!ip && status.automatic_state && !strcmp(status.automatic_state, "connected"))
        status.automatic_state = "idle";
    lease_generation++;
    next_probe_us = 0;
    probe_retry_us = internet_min_retry_us;
    portEXIT_CRITICAL(&status_lock);
}

static void set_network_error(wifi_network_error_t error)
{
    portENTER_CRITICAL(&status_lock);
    status.error = error;
    portEXIT_CRITICAL(&status_lock);
}

static void set_request_status(bool requested)
{
    portENTER_CRITICAL(&status_lock);
    status.sta_requested = requested;
    requested_profile = requested ? credentials.profile_id : 0;
    if (requested) memcpy(status.sta_ssid, credentials.ssid, sizeof(status.sta_ssid));
    portEXIT_CRITICAL(&status_lock);
}

static wifi_security_t network_security(wifi_auth_mode_t auth)
{
    switch (auth) {
    case WIFI_AUTH_OPEN: return WIFI_SECURITY_OPEN;
    case WIFI_AUTH_WEP: return WIFI_SECURITY_WEP;
    case WIFI_AUTH_WPA_PSK: return WIFI_SECURITY_WPA;
    case WIFI_AUTH_WPA_WPA2_PSK: return WIFI_SECURITY_WPA_WPA2;
    case WIFI_AUTH_OWE: return WIFI_SECURITY_OWE;
    case WIFI_AUTH_WAPI_PSK: return WIFI_SECURITY_WAPI;
    case WIFI_AUTH_WPA2_PSK: return WIFI_SECURITY_WPA2;
    case WIFI_AUTH_WPA3_PSK: return WIFI_SECURITY_WPA3;
    case WIFI_AUTH_WPA2_WPA3_PSK: return WIFI_SECURITY_TRANSITION;
    case WIFI_AUTH_ENTERPRISE:
    case WIFI_AUTH_WPA2_WPA3_ENTERPRISE: return WIFI_SECURITY_ENTERPRISE;
    case WIFI_AUTH_WPA3_ENTERPRISE: return WIFI_SECURITY_WPA3_ENTERPRISE;
    default: return WIFI_SECURITY_UNSUPPORTED;
    }
}

static void release_enterprise(wifi_enterprise_t **eap)
{
    if (!*eap) return;
    explicit_bzero(*eap, sizeof(**eap));
    free(*eap);
    *eap = NULL;
}

static void clear_pending_credentials(void)
{
    release_enterprise(&pending_credentials.enterprise);
    explicit_bzero(&pending_credentials, sizeof(pending_credentials));
}

static void clear_queued_operation(void)
{
    release_enterprise(&operation.queued.enterprise);
    explicit_bzero(&operation.queued, sizeof(operation.queued));
}

#if CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT
static bool enterprise_sdk_active;
#endif
static bool clear_active_credentials(void)
{
#if CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT
    if (credentials.enterprise) {
        // The SDK holds pointers to certificate buffers until Enterprise is disabled.
        if (enterprise_sdk_active && esp_wifi_sta_enterprise_disable() != ESP_OK) return false;
        enterprise_sdk_active = false;
        release_enterprise(&credentials.enterprise);
    }
#endif
    explicit_bzero(&credentials, sizeof(credentials));
    return true;
}

static bool valid_pem(const char *text, size_t size, const char *prefix, const char *end)
{
    return strnlen(text, size) < size && !strncmp(text, prefix, strlen(prefix)) && strstr(text, end);
}

static const uint32_t enterprise_clock_min = 1735689600; // 2025-01-01 UTC.
static const uint32_t enterprise_clock_max = 4102444800; // 2100-01-01 UTC.

bool wifi_enterprise_valid(const wifi_enterprise_t *eap)
{
    if (!eap || eap->clock_seconds < enterprise_clock_min || eap->clock_seconds >= enterprise_clock_max ||
        eap->method < WIFI_EAP_PEAP || eap->method > WIFI_EAP_TLS ||
        !eap->identity[0] || strnlen(eap->identity, sizeof(eap->identity)) == sizeof(eap->identity) ||
        !eap->server[0] || strnlen(eap->server, sizeof(eap->server)) == sizeof(eap->server) ||
        !strchr(eap->server, '.') ||
        strspn(eap->server, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-") != strlen(eap->server) ||
        !valid_pem(eap->ca, sizeof(eap->ca), "-----BEGIN CERTIFICATE-----", "-----END CERTIFICATE-----"))
        return false;
    if (eap->method == WIFI_EAP_TLS)
        return eap->inner == WIFI_EAP_INNER_NONE && !eap->username[0] && !eap->password[0] &&
               valid_pem(eap->certificate, sizeof(eap->certificate), "-----BEGIN CERTIFICATE-----", "-----END CERTIFICATE-----") &&
               (valid_pem(eap->key, sizeof(eap->key), "-----BEGIN PRIVATE KEY-----", "-----END PRIVATE KEY-----") ||
                valid_pem(eap->key, sizeof(eap->key), "-----BEGIN RSA PRIVATE KEY-----", "-----END RSA PRIVATE KEY-----") ||
                valid_pem(eap->key, sizeof(eap->key), "-----BEGIN EC PRIVATE KEY-----", "-----END EC PRIVATE KEY-----"));
    return eap->username[0] && strnlen(eap->username, sizeof(eap->username)) < sizeof(eap->username) &&
           eap->password[0] && strnlen(eap->password, sizeof(eap->password)) < sizeof(eap->password) &&
           !eap->certificate[0] && !eap->key[0] &&
           (eap->method == WIFI_EAP_PEAP ? eap->inner == WIFI_EAP_MSCHAPV2 :
                                          (eap->inner >= WIFI_EAP_MSCHAPV2 && eap->inner <= WIFI_EAP_CHAP));
}

#if CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT
static bool enterprise_pem_parses(const wifi_enterprise_t *eap)
{
    mbedtls_x509_crt certificate;
    mbedtls_x509_crt_init(&certificate);
    bool valid = mbedtls_x509_crt_parse(&certificate, (const unsigned char *)eap->ca,
                                        strlen(eap->ca) + 1) == 0;
    mbedtls_x509_crt_free(&certificate);
    if (valid && eap->method == WIFI_EAP_TLS) {
        mbedtls_x509_crt_init(&certificate);
        mbedtls_pk_context key;
        mbedtls_pk_init(&key);
        valid = mbedtls_x509_crt_parse(&certificate, (const unsigned char *)eap->certificate,
                                      strlen(eap->certificate) + 1) == 0 &&
                mbedtls_pk_parse_key(&key, (const unsigned char *)eap->key, strlen(eap->key) + 1, NULL, 0) == 0;
        mbedtls_pk_free(&key);
        mbedtls_x509_crt_free(&certificate);
    }
    return valid;
}
#endif

static profile_completion_t run_profile_job(void)
{
    profile_completion_t done = { .operation = profile_job.operation, .id = profile_job.id,
        .connection = profile_job.connection, .enabled = profile_job.enabled,
        .stops_connection = profile_job.stops_connection };
    if (done.operation != PROFILE_LOAD) {
        const vision_configuration_operation_t operation =
            done.operation == PROFILE_SAVE || done.operation == PROFILE_LAST ? VISION_CONFIG_CONNECT : VISION_CONFIG_MUTATION;
        if (!vision_configuration_execution(operation)) {
            explicit_bzero(&profile_job.profile, sizeof(profile_job.profile));
            done.error = ESP_ERR_INVALID_STATE;
            return done;
        }
    }
    switch (done.operation) {
    case PROFILE_LOAD: {
        done.error = wifi_profiles_load();
        nvs_stats_t stats;
        if (nvs_get_stats(NULL, &stats) == ESP_OK) {
            ESP_LOGI(TAG, "NVS entries available: %u of %u", (unsigned)stats.available_entries,
                     (unsigned)stats.total_entries);
        }
        break;
    }
    case PROFILE_SAVE:
        done.error = wifi_profiles_save(&profile_job.profile, &done.id, &done.updated);
        explicit_bzero(&profile_job.profile, sizeof(profile_job.profile));
        break;
    case PROFILE_LAST: done.error = wifi_profiles_note_success(done.id); break;
    case PROFILE_FORGET: done.error = wifi_profiles_forget(done.id); break;
    case PROFILE_AUTO: done.error = wifi_profiles_set_auto(done.enabled); break;
    }
    if (done.error != ESP_OK) ESP_LOGW(TAG, "Wi-Fi profile storage: %s", esp_err_to_name(done.error));
    return done;
}

static void profile_worker(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        profile_completion_t done = run_profile_job();
        while (esp_event_post(WIFI_EXTERNAL_EVENT, EXTERNAL_PROFILE_DONE, &done, sizeof(done), portMAX_DELAY) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

static bool auto_enabled(void)
{
    bool enabled;
    return wifi_profiles_list(NULL, &enabled, NULL) && enabled && wifi_get_status().profiles_available;
}

static bool auto_available(void)
{
    const wifi_status_t state = wifi_get_status();
    portENTER_CRITICAL(&status_lock);
    const bool suppressed = auto_suppressed;
    portEXIT_CRITICAL(&status_lock);
    return !suppressed && state.provisioning_available && state.channel_compatible && !state.sta_requested &&
           !state.sta_changing && !state.sta_associated && !state.profiles_busy &&
           state.scan != WIFI_SCAN_RUNNING && auto_enabled() &&
           wifi_profiles_list(NULL, NULL, NULL) != 0;
}

static esp_err_t request_profile_connection(uint32_t id, const uint8_t *hint);
static esp_err_t request_auto(uint32_t cookie)
{
    (void)cookie;
    if (!auto_enabled() || !vision_network_automatic_active()) return ESP_ERR_INVALID_STATE;
    if (vision_configuration_execution(VISION_CONFIG_SCAN)) {
        automatic_profile = 0;
        return wifi_request_scan();
    }
    return automatic_profile ? request_profile_connection(automatic_profile, automatic_hint) : ESP_ERR_NOT_FOUND;
}

static bool known_id(const uint32_t ids[WIFI_PROFILE_LIMIT], uint32_t id)
{
    for (unsigned i = 0; i < WIFI_PROFILE_LIMIT; i++) {
        if (ids[i] == id) return true;
    }
    return false;
}

static void add_failed_id(uint32_t ids[WIFI_PROFILE_LIMIT], uint32_t id)
{
    if (!id || known_id(ids, id)) return;
    for (unsigned i = 0; i < WIFI_PROFILE_LIMIT; i++) {
        if (!ids[i] || !wifi_profiles_get(ids[i], NULL)) {
            ids[i] = id;
            return;
        }
    }
}

static void timer_callback(void *arg)
{
    if (esp_event_post(WIFI_EXTERNAL_EVENT, EXTERNAL_TIMER, NULL, 0, 0) != ESP_OK) {
        // The event queue is temporarily full. A new timer may already be armed.
        (void)esp_timer_start_once(sta_timer, 100000);
    }
}

static void cancel_timer(void)
{
    deadline_us = 0;
    (void)esp_timer_stop(sta_timer);
}

static void arm_timer(uint64_t delay_us)
{
    esp_err_t err = esp_timer_start_once(sta_timer, delay_us);
    // A callback retry can already have armed the same timer with an earlier wakeup.
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_LOGW(TAG, "STA timer: %s", esp_err_to_name(err));
}

static void schedule_timer(uint64_t delay_us)
{
    cancel_timer();
    deadline_us = esp_timer_get_time() + delay_us;
    arm_timer(delay_us);
}

static void finish_attempt(wifi_network_error_t error)
{
    set_network_error(error);
    cancel_timer();
    sta_state = IDLE;
    if (recovering_channel) {
        schedule_timer(100000);
        return;
    }
    if (vision_network_automatic_active()) {
        if (error == WIFI_NETWORK_AUTH || error == WIFI_NETWORK_AUTH_EXPIRED)
            add_failed_id(auth_failed_ids, credentials.profile_id);
        else if (!previously_online)
            add_failed_id(failed_ids, credentials.profile_id);
    }
    if (!clear_active_credentials()) {
        sta_state = SUSPENDED;
        set_request_status(false);
        portENTER_CRITICAL(&status_lock);
        status.provisioning_available = false;
        status.error = WIFI_NETWORK_RECOVERY;
        portEXIT_CRITICAL(&status_lock);
        return;
    }
    wifi_config_t empty = {0};
    (void)esp_wifi_set_config(WIFI_IF_STA, &empty);
    previously_online = false;
    set_request_status(false);
}

static void mark_incompatible_channel(void)
{
    if (!recovering_channel) ESP_LOGW(TAG, "Waiting to restore the ESP-NOW channel");
    recovering_channel = true;
}

static void suspend_external(const char *reason)
{
    sta_state = SUSPENDED;
    set_link_status(false, false);
    cancel_timer();
    // Driver quiescence is unknown. Keep any SDK-owned EAP buffers alive until restart.
    if (!credentials.enterprise) (void)clear_active_credentials();
    portENTER_CRITICAL(&status_lock);
    clear_pending_credentials();
    status.sta_changing = false;
    status.sta_requested = false;
    requested_profile = 0;
    status.provisioning_available = false;
    status.error = WIFI_NETWORK_RECOVERY;
    if (status.scan == WIFI_SCAN_RUNNING) status.scan = WIFI_SCAN_FAILED;
    portEXIT_CRITICAL(&status_lock);
    ESP_LOGW(TAG, "%s, external STA suspended until restart", reason);
}

static void disconnect_external(wifi_network_error_t error)
{
    set_link_status(false, false);
    disconnect_error = error;
    set_network_error(error);
    sta_state = DISCONNECTING;
    esp_err_t err = esp_wifi_disconnect();
    if (err == ESP_OK) schedule_timer(CONNECTION_TIMEOUT * US_PER_SECOND);
    else {
        ESP_LOGW(TAG, "STA disconnect request failed (%s)", esp_err_to_name(err));
        suspend_external("Cannot confirm STA stopped");
    }
}

static bool restore_channel(void)
{
    wifi_sta_list_t clients;
    if (esp_wifi_ap_get_sta_list(&clients) != ESP_OK) return false;
    if (clients.num != 0) {
        if (!clients_notified) {
            clients_notified = true;
            ESP_LOGW(TAG, "Disconnecting SoftAP clients once to restore channel %u", coordinated_channel);
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_deauth_sta(0));
        }
        return false;
    }
    return esp_wifi_set_channel(coordinated_channel, WIFI_SECOND_CHAN_NONE) == ESP_OK && check_channel();
}

static void service_radio_request(void)
{
    portENTER_CRITICAL(&status_lock);
    const bool busy = status.profiles_busy;
    const bool requested = radio_requested && radio_result == VISION_RADIO_WAIT;
    const bool commit = radio_commit;
    const uint8_t target = radio_target;
    const int64_t deadline = radio_deadline;
    portEXIT_CRITICAL(&status_lock);
    if (!requested) return;
    int result = VISION_RADIO_FAILED;
    const bool time_left = esp_timer_get_time() < deadline;
    if (time_left && sta_state == ONLINE) {
        disconnect_external(WIFI_NETWORK_OK);
        return;
    }
    if (sta_state == DISCONNECTING) return;
    wifi_ap_record_t attached;
    if (time_left && sta_state == IDLE && survey == SURVEY_IDLE && !busy &&
        esp_wifi_sta_get_ap_info(&attached) == ESP_ERR_WIFI_NOT_CONNECT) {
        result = VISION_RADIO_READY;
        cancel_timer();
        if (commit && target != coordinated_channel) {
            const uint8_t previous = coordinated_channel;
            coordinated_channel = target;
            if (!restore_channel()) {
                coordinated_channel = previous;
                if (clients_notified) {
                    schedule_timer(100000);
                    return;
                }
                result = VISION_RADIO_FAILED;
            } else {
                portENTER_CRITICAL(&status_lock);
                status.machine_channel = target;
                portEXIT_CRITICAL(&status_lock);
                ESP_LOGI(TAG, "Station and SoftAP channel %u", (unsigned)target);
            }
        }
    }
    clients_notified = false;
    portENTER_CRITICAL(&status_lock);
    radio_result = result;
    portEXIT_CRITICAL(&status_lock);
}

static int request_radio(uint8_t target, bool commit)
{
    int result = VISION_RADIO_WAIT;
    bool post = false;
    portENTER_CRITICAL(&status_lock);
    if (!status.provisioning_available) {
        result = VISION_RADIO_FAILED;
    } else if (!target) {
        result = radio_requested && radio_result == VISION_RADIO_WAIT ? VISION_RADIO_WAIT : VISION_RADIO_READY;
    } else if (!radio_requested || (radio_result != VISION_RADIO_WAIT &&
                (radio_target != target || radio_commit != commit))) {
        radio_requested = true;
        radio_target = target;
        radio_commit = commit;
        radio_result = VISION_RADIO_WAIT;
        radio_deadline = esp_timer_get_time() + 2000000;
        post = true;
    } else if (radio_target == target && radio_commit == commit) {
        result = radio_result;
        if (result != VISION_RADIO_WAIT) radio_requested = false;
    }
    portEXIT_CRITICAL(&status_lock);
    if (post && esp_event_post(WIFI_EXTERNAL_EVENT, EXTERNAL_RADIO, NULL, 0, 0) != ESP_OK) {
        portENTER_CRITICAL(&status_lock);
        radio_requested = false;
        portEXIT_CRITICAL(&status_lock);
        return VISION_RADIO_FAILED;
    }
    return result;
}

static void discover_external(void)
{
    if (!check_channel()) {
        mark_incompatible_channel();
        if (!restore_channel()) {
            if (++recovery_attempts >= RECOVERY_ATTEMPTS) suspend_external("Cannot restore the ESP-NOW channel");
            else schedule_timer(US_PER_SECOND);
            return;
        }
    }
    if (recovering_channel) {
        recovering_channel = false;
        clients_notified = false;
        recovery_attempts = 0;
        if (previously_online || wifi_get_status().error != WIFI_NETWORK_OK) {
            finish_attempt(WIFI_NETWORK_CHANNEL);
            return;
        }
    }

    if (!vision_configuration_execution(VISION_CONFIG_CONNECT)) {
        finish_attempt(WIFI_NETWORK_UNAVAILABLE);
        return;
    }
    if (!credentials.ssid[0]) return;
    set_network_error(WIFI_NETWORK_OK);
    wifi_scan_config_t scan = {
        .ssid = credentials.ssid[0] ? (uint8_t *)credentials.ssid : NULL,
        .bssid = credentials.bssid_set ? credentials.bssid : NULL,
        .channel = coordinated_channel, .show_hidden = credentials.hidden,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active = { .min = 30, .max = 80 },
    };
    esp_err_t err = esp_wifi_scan_start(&scan, false);
    if (err == ESP_OK) {
        sta_state = SCANNING;
        schedule_timer(CONNECTION_TIMEOUT * US_PER_SECOND);
    } else {
        ESP_LOGW(TAG, "STA discovery request failed (%s)", esp_err_to_name(err));
        finish_attempt(WIFI_NETWORK_FAILED);
    }
}

static void use_saved_credentials(credentials_t *target, const wifi_profile_t *saved)
{
    memcpy(target->ssid, saved->info.ssid, sizeof(target->ssid));
    memcpy(target->password, saved->password, sizeof(target->password));
    memcpy(target->bssid, saved->hidden_bssid, sizeof(target->bssid));
    const uint8_t no_bssid[6] = {0};
    target->hidden = memcmp(target->bssid, no_bssid, sizeof(target->bssid)) != 0;
    target->bssid_set = target->hidden;
    target->security = saved->info.security;
    target->profile_id = saved->info.id;
}

static bool better_ap(const wifi_ap_record_t *record, int best_rssi)
{
    return record->rssi > best_rssi ||
           (record->rssi == best_rssi && memcmp(record->bssid, selected_bssid, sizeof(selected_bssid)) < 0);
}

static wifi_network_error_t select_external_ap(uint32_t scan_status)
{
    wifi_ap_record_t record;
    uint16_t count = 0;
    int best_rssi = INT8_MIN - 1;
    wifi_network_error_t error = scan_status == 0 ? WIFI_NETWORK_UNAVAILABLE : WIFI_NETWORK_FAILED;
    if (scan_status == 0 && esp_wifi_scan_get_ap_num(&count) == ESP_OK) {
        while (count-- && esp_wifi_scan_get_ap_record(&record) == ESP_OK) {
            wifi_security_t security = network_security(record.authmode);
            if (credentials.bssid_set && memcmp(record.bssid, credentials.bssid, sizeof(record.bssid))) continue;
            if (strncmp((const char *)record.ssid, credentials.ssid, WIFI_SSID_LIMIT) != 0 &&
                !(credentials.hidden && !record.ssid[0] &&
                  !memcmp(record.bssid, credentials.bssid, sizeof(record.bssid)))) continue;
            if (record.primary != coordinated_channel) {
                error = WIFI_NETWORK_CHANNEL;
                continue;
            }
            if (credentials.security != security ||
                (!credentials.enterprise && !wifi_profile_valid_password(credentials.password, security))) {
                error = WIFI_NETWORK_SECURITY;
                continue;
            }
            if (better_ap(&record, best_rssi)) {
                memcpy(selected_bssid, record.bssid, sizeof(selected_bssid));
                best_rssi = record.rssi;
            }
        }
    }
    esp_wifi_clear_ap_list();
    return best_rssi >= INT8_MIN ? WIFI_NETWORK_OK : error;
}

static wifi_auth_mode_t external_auth_threshold(wifi_security_t security)
{
    switch (security) {
    case WIFI_SECURITY_OPEN: return WIFI_AUTH_OPEN;
    case WIFI_SECURITY_WEP: return WIFI_AUTH_WEP;
    case WIFI_SECURITY_WPA: case WIFI_SECURITY_WPA_WPA2: return WIFI_AUTH_WPA_PSK;
    case WIFI_SECURITY_WPA3: return WIFI_AUTH_WPA3_PSK;
    case WIFI_SECURITY_OWE: return WIFI_AUTH_OWE;
    case WIFI_SECURITY_ENTERPRISE: return WIFI_AUTH_ENTERPRISE;
    case WIFI_SECURITY_WPA3_ENTERPRISE: return WIFI_AUTH_WPA3_ENTERPRISE;
    default: return WIFI_AUTH_WPA2_PSK;
    }
}

#if CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT
static esp_err_t enable_enterprise(const wifi_enterprise_t *eap)
{
    struct timeval now = {0};
    if (gettimeofday(&now, NULL) != 0) return ESP_FAIL;
    if (now.tv_sec < enterprise_clock_min) {
        // The operator confirms this clock through the authorized local portal before association.
        const struct timeval supplied = { .tv_sec = eap->clock_seconds };
        if (settimeofday(&supplied, NULL) != 0) return ESP_FAIL;
    } else if (llabs((int64_t)now.tv_sec - eap->clock_seconds) > 120) {
        ESP_LOGW(TAG, "Enterprise clock mismatch; check the operator device date and Camera time");
        return ESP_ERR_INVALID_STATE;
    }
    const esp_eap_method_t methods[] = { ESP_EAP_TYPE_NONE, ESP_EAP_TYPE_PEAP, ESP_EAP_TYPE_TTLS, ESP_EAP_TYPE_TLS };
    static const esp_eap_ttls_phase2_types phases[] = {
        ESP_EAP_TTLS_PHASE2_EAP, ESP_EAP_TTLS_PHASE2_MSCHAPV2, ESP_EAP_TTLS_PHASE2_MSCHAP,
        ESP_EAP_TTLS_PHASE2_PAP, ESP_EAP_TTLS_PHASE2_CHAP
    };
    // Requiring both a CA and a server name avoids accepting an arbitrary RADIUS certificate.
    esp_err_t err = esp_eap_client_set_eap_methods(methods[eap->method]);
    if (err == ESP_OK) err = esp_eap_client_set_identity((const unsigned char *)eap->identity, strlen(eap->identity));
    if (err == ESP_OK) err = esp_eap_client_set_ca_cert((const unsigned char *)eap->ca, strlen(eap->ca) + 1);
    if (err == ESP_OK) err = esp_eap_client_set_domain_name(eap->server);
    if (err == ESP_OK) err = esp_eap_client_set_disable_time_check(false);
    if (err == ESP_OK && eap->method == WIFI_EAP_TLS)
        err = esp_eap_client_set_certificate_and_key((const unsigned char *)eap->certificate, strlen(eap->certificate) + 1,
                                                    (const unsigned char *)eap->key, strlen(eap->key) + 1, NULL, 0);
    if (err == ESP_OK && eap->method != WIFI_EAP_TLS) {
        err = esp_eap_client_set_username((const unsigned char *)eap->username, strlen(eap->username));
        if (err == ESP_OK) err = esp_eap_client_set_password((const unsigned char *)eap->password, strlen(eap->password));
        if (err == ESP_OK && eap->method == WIFI_EAP_TTLS) err = esp_eap_client_set_ttls_phase2_method(phases[eap->inner]);
    }
    if (err == ESP_OK) err = esp_wifi_sta_enterprise_enable();
    if (err != ESP_OK) {
        esp_eap_client_clear_ca_cert();
        esp_eap_client_clear_certificate_and_key();
        esp_eap_client_clear_identity();
        esp_eap_client_clear_username();
        esp_eap_client_clear_password();
        (void)esp_eap_client_set_domain_name(NULL);
    }
    return err;
}
#endif

static void connect_external(uint32_t scan_status)
{
    if (!vision_configuration_execution(VISION_CONFIG_CONNECT)) {
        (void)esp_wifi_clear_ap_list();
        finish_attempt(WIFI_NETWORK_UNAVAILABLE);
        return;
    }
    wifi_network_error_t selection = select_external_ap(scan_status);
    if (selection != WIFI_NETWORK_OK) {
        finish_attempt(selection);
        return;
    }
    if (!check_channel()) {
        mark_incompatible_channel();
        sta_state = IDLE;
        schedule_timer(100000);
        return;
    }
    wifi_config_t config = { .sta = {
        .channel = coordinated_channel,
        .bssid_set = true, .scan_method = WIFI_FAST_SCAN,
        .threshold = { .rssi = -127, .authmode = external_auth_threshold(credentials.security) },
        .pmf_cfg = { .capable = true, .required = credentials.security == WIFI_SECURITY_OWE ||
                                                  credentials.security == WIFI_SECURITY_WPA3 ||
                                                  credentials.security == WIFI_SECURITY_WPA3_ENTERPRISE },
        .owe_enabled = credentials.security == WIFI_SECURITY_OWE,
    } };
    memcpy(config.sta.ssid, credentials.ssid, sizeof(config.sta.ssid));
    memcpy(config.sta.password, credentials.password, sizeof(config.sta.password));
    memcpy(config.sta.bssid, selected_bssid, sizeof(selected_bssid));
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &config);
    explicit_bzero(&config, sizeof(config));
#if CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT
    if (err == ESP_OK && credentials.enterprise) {
        err = enable_enterprise(credentials.enterprise);
        enterprise_sdk_active = err == ESP_OK;
        if (err != ESP_OK) release_enterprise(&credentials.enterprise);
    }
#endif
    if (err == ESP_OK) err = esp_wifi_connect();
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Compatible external AP found on channel %u", coordinated_channel);
        sta_state = CONNECTING;
        schedule_timer(CONNECTION_TIMEOUT * US_PER_SECOND);
    } else {
        ESP_LOGW(TAG, "STA association request failed (%s)", esp_err_to_name(err));
        finish_attempt(WIFI_NETWORK_FAILED);
    }
}

static void accept_station_ip(const ip_event_got_ip_t *event);

static void publish_scan(wifi_scan_status_t result, size_t count)
{
    portENTER_CRITICAL(&status_lock);
    scan_count = count;
    scan_ready_at = result == WIFI_SCAN_READY ? esp_timer_get_time() : 0;
    status.scan = result;
    portEXIT_CRITICAL(&status_lock);
}

static void finish_survey(bool success)
{
    cancel_timer();
    survey = SURVEY_IDLE;
    size_t count = 0;
    uint16_t available = 0;
    const bool automatic = vision_network_automatic_active();
    if (success) success = esp_wifi_scan_get_ap_num(&available) == ESP_OK;
    while (success && available-- && count < WIFI_NETWORK_LIMIT) {
        wifi_ap_record_t record;
        success = esp_wifi_scan_get_ap_record(&record) == ESP_OK;
        if (!success) break;
        const wifi_security_t security = network_security(record.authmode);
        record.ssid[WIFI_SSID_LIMIT] = '\0';
        if (automatic && (!vision_network_channel_allowed(record.primary) ||
            !wifi_profiles_find((const char *)record.ssid, security, record.bssid))) continue;
        bool duplicate = false;
        for (size_t i = 0; i < count; i++) {
            if (!memcmp(scan_results[i].bssid, record.bssid, sizeof(record.bssid))) duplicate = true;
        }
        if (duplicate) continue;
        wifi_network_t *result = &scan_results[count++];
        memcpy(result->ssid, record.ssid, WIFI_SSID_LIMIT);
        result->ssid[WIFI_SSID_LIMIT] = '\0';
        memcpy(result->bssid, record.bssid, sizeof(result->bssid));
        result->channel = record.primary;
        result->rssi = record.rssi;
        result->security = security;
    }
    esp_wifi_clear_ap_list();
    bool compatible = check_channel();
    publish_scan(success && compatible ? WIFI_SCAN_READY : WIFI_SCAN_FAILED,
                 success && compatible ? count : 0);
    ESP_LOGI(TAG, "Protected scan %s, %u results", success && compatible ? "complete" : "failed", (unsigned)count);
    if (!compatible) {
        mark_incompatible_channel();
        if (sta_state == ONLINE || sta_state == ASSOCIATED) disconnect_external(WIFI_NETWORK_CHANNEL);
        else discover_external();
    } else if (sta_state == ASSOCIATED) {
        ip_event_got_ip_t lease = { .esp_netif = sta_netif, .ip_changed = true };
        if (esp_netif_get_ip_info(sta_netif, &lease.ip_info) == ESP_OK && lease.ip_info.ip.addr) {
            accept_station_ip(&lease);
        }
        if (sta_state == ASSOCIATED) schedule_timer(CONNECTION_TIMEOUT * US_PER_SECOND);
    } else if (sta_state == IDLE && credentials.ssid[0]) {
        finish_attempt(WIFI_NETWORK_UNAVAILABLE);
    }
}

static void start_survey(void)
{
    if (!vision_configuration_execution(VISION_CONFIG_SCAN)) {
        publish_scan(WIFI_SCAN_FAILED, 0);
        return;
    }
    if (recovering_channel || (sta_state != IDLE && sta_state != ONLINE)) {
        publish_scan(WIFI_SCAN_BUSY, 0);
        return;
    }
    wifi_scan_config_t scan = {
        .channel = 0, .show_hidden = true, .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time = { .active = { .min = 20, .max = 45 }, .passive = 60 },
        .home_chan_dwell_time = 30,
    };
    if (esp_wifi_scan_start(&scan, false) != ESP_OK) {
        publish_scan(WIFI_SCAN_FAILED, 0);
        return;
    }
    survey = SURVEY_SCANNING;
    ESP_LOGI(TAG, "Protected scan started");
    schedule_timer(2500000);
}

static void apply_change(void)
{
    applying_change = false;
    if (!clear_active_credentials()) {
        suspend_external("Cannot clear Enterprise configuration");
        return;
    }
    connection_tag++;
    if (!vision_network_automatic_active()) memset(failed_ids, 0, sizeof(failed_ids));
    cancel_timer();
    set_link_status(false, false);
    wifi_config_t empty = {0};
    (void)esp_wifi_set_config(WIFI_IF_STA, &empty);
    previously_online = false;
    sta_state = IDLE;
    portENTER_CRITICAL(&status_lock);
    credentials = pending_credentials;
    explicit_bzero(&pending_credentials, sizeof(pending_credentials));
    status.sta_changing = false;
    status.sta_requested = credentials.ssid[0] != '\0';
    requested_profile = credentials.profile_id;
    memcpy(status.sta_ssid, credentials.ssid, sizeof(status.sta_ssid));
    status.error = WIFI_NETWORK_OK;
    portEXIT_CRITICAL(&status_lock);
    if (credentials.ssid[0] || recovering_channel || !check_channel()) discover_external();
}

static void stop_for_change(void)
{
    switch (sta_state) {
    case SCANNING:
        if (esp_wifi_scan_stop() == ESP_OK) {
            sta_state = SCAN_STOPPING;
            schedule_timer(CONNECTION_TIMEOUT * US_PER_SECOND);
        } else suspend_external("STA scan stop failed");
        break;
    case CONNECTING:
    case ASSOCIATED:
    case ONLINE:
        disconnect_external(WIFI_NETWORK_OK);
        break;
    case IDLE:
        apply_change();
        break;
    default: break;
    }
}

static bool probe_tcp(const struct sockaddr *remote, socklen_t remote_size, uint32_t sta_ip)
{
    struct ifreq interface = {0};
    if (esp_netif_get_netif_impl_name(sta_netif, interface.ifr_name) != ESP_OK || !interface.ifr_name[0]) return false;
    int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd < 0) return false;
    struct sockaddr_in local = { .sin_family = AF_INET, .sin_addr.s_addr = sta_ip };
    bool connected = false;
    if (setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, &interface, sizeof(interface)) == 0 &&
        bind(fd, (const struct sockaddr *)&local, sizeof(local)) == 0 &&
        fcntl(fd, F_SETFL, O_NONBLOCK) == 0) {
        if (connect(fd, remote, remote_size) == 0) {
            connected = true;
        } else if (errno == EINPROGRESS && fd < FD_SETSIZE) {
            struct timeval timeout = { .tv_sec = 3 };
            fd_set writable;
            FD_ZERO(&writable);
            FD_SET(fd, &writable);
            int error = 0;
            socklen_t length = sizeof(error);
            connected = select(fd + 1, NULL, &writable, NULL, &timeout) > 0 &&
                        getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &length) == 0 && error == 0;
        }
    }
    close(fd);
    return connected;
}

// Called with status_lock held, after verifying the lease generation.
static void schedule_next_probe(bool connected, int64_t now)
{
    status.internet_verified = connected;
    status.internet_state = connected ? "reachable" : "failed";
    if (connected) {
        internet_verified_at_us = now;
        next_probe_us = now + internet_refresh_us;
        probe_retry_us = internet_min_retry_us;
    } else {
        next_probe_us = now + probe_retry_us;
        probe_retry_us = probe_retry_us < internet_max_retry_us / 2
            ? 2 * probe_retry_us : internet_max_retry_us;
    }
}

static void internet_probe(void *arg)
{
    unsigned generation = (unsigned)(uintptr_t)arg;
    bool connected = false;
    esp_netif_ip_info_t info;
    esp_netif_dns_info_t dns;
    if (esp_netif_get_default_netif() == sta_netif &&
        esp_netif_get_ip_info(sta_netif, &info) == ESP_OK && info.ip.addr && info.gw.addr &&
        esp_netif_get_dns_info(sta_netif, ESP_NETIF_DNS_MAIN, &dns) == ESP_OK &&
        dns.ip.type == ESP_IPADDR_TYPE_V4 && dns.ip.u_addr.ip4.addr) {
        struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM };
        struct addrinfo *destination;
        char service[6];
        snprintf(service, sizeof(service), "%u", WIFI_DIAGNOSTIC_PORT);
        if (getaddrinfo(WIFI_DIAGNOSTIC_HOST, service, &hints, &destination) == 0) {
            ESP_LOGI(TAG, "Diagnostic DNS resolved %s", WIFI_DIAGNOSTIC_HOST);
            connected = probe_tcp(destination->ai_addr, destination->ai_addrlen, info.ip.addr);
            freeaddrinfo(destination);
        } else {
            ESP_LOGW(TAG, "Diagnostic DNS did not resolve %s", WIFI_DIAGNOSTIC_HOST);
        }
    }
    portENTER_CRITICAL(&status_lock);
    bool current = generation == lease_generation && status.sta_has_ip && status.channel_compatible;
    if (current) schedule_next_probe(connected, esp_timer_get_time());
    probe_running = false;
    portEXIT_CRITICAL(&status_lock);
    if (current && connected) ESP_LOGI(TAG, "Diagnostic outbound TCP connected");
    if (current && !connected) ESP_LOGW(TAG, "Diagnostic outbound TCP unverified");
    vTaskDelete(NULL);
}

static void start_internet_probe(void)
{
    if (sizeof(WIFI_DIAGNOSTIC_HOST) == 1) return;
    portENTER_CRITICAL(&status_lock);
    const int64_t now = esp_timer_get_time();
    const bool start = !probe_running && status.sta_has_ip && status.channel_compatible && now >= next_probe_us;
    if (start) {
        probe_running = true;
        if (!status.internet_verified || now - internet_verified_at_us >= internet_verification_us) {
            status.internet_verified = false;
            status.internet_state = "pending";
        }
    }
    unsigned generation = lease_generation;
    portEXIT_CRITICAL(&status_lock);
    if (start && xTaskCreate(internet_probe, "wifi_probe", 4096, (void *)(uintptr_t)generation, 2, NULL) != pdPASS) {
        portENTER_CRITICAL(&status_lock);
        probe_running = false;
        if (generation == lease_generation && status.sta_has_ip && status.channel_compatible)
            schedule_next_probe(false, esp_timer_get_time());
        portEXIT_CRITICAL(&status_lock);
        ESP_LOGW(TAG, "Cannot start optional Internet probe");
    }
}

static void probe_tick(void *arg)
{
    (void)arg;
    start_internet_probe();
}

static bool subnets_overlap(const esp_netif_ip_info_t *ap, const esp_netif_ip_info_t *sta)
{
    return ((ap->ip.addr ^ sta->ip.addr) & ap->netmask.addr & sta->netmask.addr) == 0;
}

static void set_active_profile(uint32_t id)
{
    portENTER_CRITICAL(&status_lock);
    if (status.active_profile != id) {
        status.active_profile = id;
        status.profiles_revision++;
    }
    portEXIT_CRITICAL(&status_lock);
}

static bool reserve_storage(profile_operation_t operation, uint32_t id, bool enabled)
{
    if (!profile_task || !status.profiles_available || status.profiles_busy) return false;
    profile_job.operation = operation;
    profile_job.id = id;
    profile_job.enabled = enabled;
    profile_job.stops_connection = operation == PROFILE_FORGET && requested_profile == id;
    status.profiles_busy = true;
    status.profile_result = WIFI_PROFILE_OK;
    return true;
}

static void record_connection(void)
{
    if (!credentials.remember && !credentials.profile_id) return;
    if (!credentials.remember) {
        set_active_profile(credentials.profile_id);
        for (unsigned i = 0; i < WIFI_PROFILE_LIMIT; i++) {
            if (auth_failed_ids[i] == credentials.profile_id) auth_failed_ids[i] = 0;
        }
        uint32_t last;
        wifi_profiles_list(NULL, NULL, &last);
        if (last == credentials.profile_id) return;
    }

    portENTER_CRITICAL(&status_lock);
    bool accepted = reserve_storage(credentials.remember ? PROFILE_SAVE : PROFILE_LAST, credentials.profile_id, false);
    if (accepted && credentials.remember) {
        profile_job.connection = connection_tag;
        profile_job.profile.info.security = credentials.security;
        memcpy(profile_job.profile.info.ssid, credentials.ssid, sizeof(credentials.ssid));
        memcpy(profile_job.profile.password, credentials.password, sizeof(credentials.password));
        if (credentials.hidden) memcpy(profile_job.profile.hidden_bssid, selected_bssid, sizeof(selected_bssid));
    } else if (!accepted) {
        if (credentials.remember) credentials.profile_id = requested_profile = 0;
        credentials.remember = false;
        status.profile_result = WIFI_PROFILE_SAVE_FAILED;
    }
    portEXIT_CRITICAL(&status_lock);
    if (accepted) xTaskNotifyGive(profile_task);
}

static void profile_completed(const profile_completion_t *done)
{
    bool success = done->error == ESP_OK;
    bool stop = success && sta_state != SUSPENDED &&
                           ((done->operation == PROFILE_FORGET && (done->stops_connection || credentials.profile_id == done->id)) ||
                            (done->operation == PROFILE_AUTO && !done->enabled &&
                             vision_network_automatic_active() && sta_state != ONLINE));
    wifi_profile_result_t result = WIFI_PROFILE_OK;
    if (!success) {
        result = done->operation == PROFILE_SAVE ? (done->error == ESP_ERR_NO_MEM ? WIFI_PROFILE_FULL :
                    WIFI_PROFILE_SAVE_FAILED) : WIFI_PROFILE_STORAGE_FAILED;
    } else if (done->operation == PROFILE_SAVE) {
        result = done->updated ? WIFI_PROFILE_UPDATED : WIFI_PROFILE_SAVED;
    } else if (done->operation == PROFILE_FORGET) {
        result = WIFI_PROFILE_FORGOTTEN;
    } else if (done->operation == PROFILE_AUTO) {
        result = WIFI_PROFILE_PREFERENCE;
    }

    portENTER_CRITICAL(&status_lock);
    status.profiles_busy = false;
    status.profile_result = result;
    if (success && done->operation == PROFILE_AUTO) auto_suppressed = !done->enabled;
    if (done->operation == PROFILE_LOAD) status.profiles_available = success;
    if (success) status.profiles_revision++;
    if (stop) status.sta_changing = true;
    portEXIT_CRITICAL(&status_lock);

    if (done->operation == PROFILE_SAVE && done->connection == connection_tag && credentials.remember) {
        credentials.remember = false;
        credentials.profile_id = success ? done->id : 0;
        set_request_status(true);
        if (success) {
            credentials.bssid_set = false;
            for (unsigned i = 0; i < WIFI_PROFILE_LIMIT; i++) {
                if (auth_failed_ids[i] == done->id) auth_failed_ids[i] = 0;
            }
            if (sta_state == ONLINE) set_active_profile(done->id);
        }
    }
    if (stop) {
        applying_change = true;
        stop_for_change();
    }
}

static void accept_station_ip(const ip_event_got_ip_t *event)
{
    if (survey != SURVEY_IDLE || event->esp_netif != sta_netif ||
        (sta_state != ASSOCIATED && sta_state != ONLINE)) return;
    esp_netif_ip_info_t current;
    if (esp_netif_get_ip_info(sta_netif, &current) != ESP_OK ||
        current.ip.addr != event->ip_info.ip.addr) return;
    if (!check_channel()) {
        mark_incompatible_channel();
        disconnect_external(WIFI_NETWORK_CHANNEL);
        return;
    }
    esp_netif_ip_info_t ap;
    const esp_netif_ip_info_t *ip = &event->ip_info;
    if (!ip->ip.addr || !ip->netmask.addr || esp_netif_get_ip_info(softap_netif, &ap) != ESP_OK) {
        disconnect_external(WIFI_NETWORK_DHCP);
        return;
    }
    if (subnets_overlap(&ap, ip)) {
        ESP_LOGW(TAG, "AP/STA subnet overlap");
        disconnect_external(WIFI_NETWORK_SUBNET);
        return;
    }
    if (sta_state == ONLINE && !event->ip_changed) return;
    cancel_timer();
    sta_state = ONLINE;
    bool first_lease = !previously_online;
    previously_online = true;
    set_link_status(true, ip->ip.addr);
    set_network_error(WIFI_NETWORK_OK);
    if (first_lease) record_connection();
    else if (credentials.profile_id && !credentials.remember) set_active_profile(credentials.profile_id);
    ESP_LOGI(TAG, "STA IP " IPSTR ", gateway " IPSTR, IP2STR(&ip->ip), IP2STR(&ip->gw));
    esp_netif_dns_info_t dns;
    bool has_dns = esp_netif_get_dns_info(sta_netif, ESP_NETIF_DNS_MAIN, &dns) == ESP_OK &&
                   dns.ip.type == ESP_IPADDR_TYPE_V4 && dns.ip.u_addr.ip4.addr != 0;
    if (has_dns) ESP_LOGI(TAG, "STA DNS " IPSTR, IP2STR(&dns.ip.u_addr.ip4));
    if (ip->gw.addr && has_dns && esp_netif_get_default_netif() == sta_netif) start_internet_probe();
    else ESP_LOGW(TAG, "STA lease lacks a default route, gateway or IPv4 DNS");
}

static void dispatch_external_event(esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EXTERNAL_EVENT && id == EXTERNAL_PROFILE_DONE) {
        profile_completed(data);
        return;
    }
    if (sta_state == SUSPENDED) {
        if (base == WIFI_EVENT && id == WIFI_EVENT_HOME_CHANNEL_CHANGE) check_channel();
        if (base == WIFI_EVENT && id == WIFI_EVENT_SCAN_DONE) esp_wifi_clear_ap_list();
        return;
    }
    if (base == WIFI_EXTERNAL_EVENT) {
        if (id == EXTERNAL_SCAN) start_survey();
        else if (id == EXTERNAL_CHANGE) {
            if (vision_configuration_execution(VISION_CONFIG_CONNECT) ||
                vision_configuration_execution(VISION_CONFIG_DISCONNECT)) {
                applying_change = true;
                stop_for_change();
            } else {
                portENTER_CRITICAL(&status_lock);
                clear_pending_credentials();
                status.sta_changing = false;
                status.error = WIFI_NETWORK_UNAVAILABLE;
                portEXIT_CRITICAL(&status_lock);
            }
        } else if (id == EXTERNAL_REVOKE) {
            cancellation_requested = true;
            if (survey == SURVEY_SCANNING && esp_wifi_scan_stop() == ESP_OK) {
                survey = SURVEY_STOPPING;
                schedule_timer(1000000);
            }
            if (sta_state == SCANNING && esp_wifi_scan_stop() == ESP_OK) {
                sta_state = SCAN_STOPPING;
                schedule_timer(CONNECTION_TIMEOUT * US_PER_SECOND);
            } else if (sta_state == CONNECTING || sta_state == ASSOCIATED) {
                disconnect_external(WIFI_NETWORK_UNAVAILABLE);
            } else if (sta_state == IDLE && survey == SURVEY_IDLE && !recovering_channel) {
                finish_attempt(WIFI_NETWORK_UNAVAILABLE);
            }
        }
        else if (id == EXTERNAL_TIMER && deadline_us) {
            int64_t remaining = deadline_us - esp_timer_get_time();
            if (remaining > 0) {
                arm_timer(remaining);
                return;
            }
            deadline_us = 0;
            if (survey != SURVEY_IDLE) {
                if (survey == SURVEY_SCANNING && esp_wifi_scan_stop() == ESP_OK) {
                    survey = SURVEY_STOPPING;
                    schedule_timer(1000000);
                } else suspend_external("Provisioning scan stop unconfirmed");
                return;
            }
            switch (sta_state) {
            case IDLE:
                if (!applying_change) discover_external();
                break;
            case CONNECTING:
            case ASSOCIATED:
                ESP_LOGW(TAG, "STA association or DHCP timed out");
                disconnect_external(sta_state == ASSOCIATED ? WIFI_NETWORK_DHCP : WIFI_NETWORK_ASSOC_TIMEOUT);
                break;
            case SCANNING:
                if (esp_wifi_scan_stop() == ESP_OK) {
                    sta_state = SCAN_STOPPING;
                    schedule_timer(CONNECTION_TIMEOUT * US_PER_SECOND);
                } else suspend_external("STA scan stop failed");
                break;
            case SCAN_STOPPING:
                suspend_external("STA scan stop unconfirmed");
                break;
            case DISCONNECTING:
                suspend_external("STA disconnect unconfirmed");
                break;
            default: break;
            }
        }
        return;
    }
    if (base == IP_EVENT) {
        if (id == IP_EVENT_STA_GOT_IP) accept_station_ip(data);
        if (id == IP_EVENT_STA_LOST_IP && sta_state == ONLINE) {
            set_link_status(true, 0);
            sta_state = ASSOCIATED;
            if (survey == SURVEY_IDLE) schedule_timer(CONNECTION_TIMEOUT * US_PER_SECOND);
            ESP_LOGW(TAG, "STA lost its IP address");
        }
        return;
    }

    switch (id) {
    case WIFI_EVENT_SCAN_DONE:
        if (survey != SURVEY_IDLE) {
            finish_survey(survey == SURVEY_SCANNING && ((const wifi_event_sta_scan_done_t *)data)->status == 0);
        } else if (sta_state == SCANNING && !applying_change) {
            connect_external(((const wifi_event_sta_scan_done_t *)data)->status);
        }
        else if (sta_state == SCANNING || sta_state == SCAN_STOPPING) {
            esp_wifi_clear_ap_list();
            if (applying_change) apply_change();
            else finish_attempt(WIFI_NETWORK_FAILED);
        }
        else esp_wifi_clear_ap_list();
        break;
    case WIFI_EVENT_STA_CONNECTED: {
        if (sta_state != CONNECTING) break;
        const wifi_event_sta_connected_t *event = data;
        bool compatible = check_channel();
        if (!compatible || event->channel != coordinated_channel ||
            memcmp(event->bssid, selected_bssid, sizeof(selected_bssid)) != 0) {
            if (!compatible) mark_incompatible_channel();
            disconnect_external(!compatible || event->channel != coordinated_channel ? WIFI_NETWORK_CHANNEL : WIFI_NETWORK_BSSID);
            break;
        }
        sta_state = ASSOCIATED;
        set_link_status(true, 0);
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            portENTER_CRITICAL(&status_lock);
            status.sta_rssi = ap.rssi;
            portEXIT_CRITICAL(&status_lock);
        }
        schedule_timer(CONNECTION_TIMEOUT * US_PER_SECOND);
        ESP_LOGI(TAG, "STA associated on channel %u", (unsigned)event->channel);
        break;
    }
    case WIFI_EVENT_STA_DISCONNECTED: {
        if (sta_state == IDLE || sta_state == SCANNING || sta_state == SCAN_STOPPING) break;
        const wifi_event_sta_disconnected_t *event = data;
        const uint8_t unknown_bssid[6] = {0};
        if (sta_state != DISCONNECTING && memcmp(event->bssid, unknown_bssid, sizeof(unknown_bssid)) &&
            memcmp(event->bssid, selected_bssid, sizeof(selected_bssid))) break;
        ESP_LOGW(TAG, "STA disconnected, reason %u", (unsigned)event->reason);
        set_link_status(false, 0);
        if (survey != SURVEY_IDLE) {
            sta_state = IDLE;
            break;
        }
        if (!check_channel()) mark_incompatible_channel();
        if (applying_change) {
            apply_change();
            break;
        }
        wifi_network_error_t error = WIFI_NETWORK_FAILED;
        if (sta_state == DISCONNECTING) error = disconnect_error;
        else if (event->reason == WIFI_REASON_AUTH_EXPIRE) error = WIFI_NETWORK_AUTH_EXPIRED;
        else if (event->reason == WIFI_REASON_AUTH_FAIL || event->reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT ||
                 event->reason == WIFI_REASON_HANDSHAKE_TIMEOUT || event->reason == WIFI_REASON_802_1X_AUTH_FAILED) {
            error = WIFI_NETWORK_AUTH;
        }
        finish_attempt(error);
        break;
    }
    case WIFI_EVENT_HOME_CHANNEL_CHANGE:
        if (survey != SURVEY_IDLE) break;
        if (check_channel()) break;
        mark_incompatible_channel();
        if (sta_state == CONNECTING || sta_state == ASSOCIATED || sta_state == ONLINE) {
            disconnect_external(WIFI_NETWORK_CHANNEL);
        }
        else if (sta_state == IDLE) schedule_timer(100000);
        break;
    default: break;
    }
}

static void external_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    portENTER_CRITICAL(&status_lock);
    const bool tuning = radio_requested && radio_result == VISION_RADIO_WAIT;
    portEXIT_CRITICAL(&status_lock);
    if (!(tuning && base == WIFI_EXTERNAL_EVENT && (id == EXTERNAL_TIMER || id == EXTERNAL_RADIO) && sta_state == IDLE))
        dispatch_external_event(base, id, data);
    service_radio_request();
    const bool busy = applying_change || recovering_channel || survey != SURVEY_IDLE ||
        sta_state == SCANNING || sta_state == SCAN_STOPPING || sta_state == CONNECTING ||
        sta_state == ASSOCIATED || sta_state == DISCONNECTING;
    portENTER_CRITICAL(&status_lock);
    const uint32_t serial = operation.live && observed_sta != sta_state ? operation.view.serial : 0;
    observed_sta = sta_state;
    protected_wifi_busy = busy || (sta_state == SUSPENDED && cancellation_requested);
    if (base == WIFI_EXTERNAL_EVENT && id == EXTERNAL_REVOKE) {
        cancellation_posted = false;
        cancellation_delivered = true;
    }
    portEXIT_CRITICAL(&status_lock);
    if (serial) {
        const char *stage = sta_state == SCANNING ? "searching" : sta_state == CONNECTING ? "associating" :
            sta_state == ASSOCIATED ? "waiting_for_ip" : sta_state == ONLINE ? "sta_ip_available" :
            sta_state == DISCONNECTING ? "disconnecting" : NULL;
        if (stage) ESP_LOGI("NetworkOperation", "id=%lu Wi-Fi=%s", (unsigned long)serial, stage);
    }
}
#endif

#if !WIFI_EXTERNAL_STA
bool wifi_enterprise_valid(const wifi_enterprise_t *eap)
{
    (void)eap;
    return false;
}
#endif

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
#if WIFI_STA_ONLY
    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *event = event_data;
        portENTER_CRITICAL(&status_lock);
        status.sta_has_ip = status.sta_associated && event->ip_info.ip.addr != 0;
        portEXIT_CRITICAL(&status_lock);
        ESP_LOGI(TAG, "STA web interface http://" IPSTR, IP2STR(&event->ip_info.ip));
        return;
    }
    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_LOST_IP) {
        portENTER_CRITICAL(&status_lock);
        status.sta_has_ip = false;
        portEXIT_CRITICAL(&status_lock);
        return;
    }
#endif
    if (event_base != WIFI_EVENT) return;

    switch (event_id) {
#if WIFI_HAS_AP
    case WIFI_EVENT_AP_START: {
        esp_netif_ip_info_t info;
        esp_err_t err = esp_netif_get_ip_info(arg, &info);
        portENTER_CRITICAL(&status_lock);
        status.softap_available = err == ESP_OK && info.ip.addr != 0;
        void (*callback)(void) = status.softap_available ? ap_ready_callback : NULL;
        if (callback) ap_ready_callback = NULL;
        portEXIT_CRITICAL(&status_lock);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Access point ready, SSID %s, web interface http://" IPSTR,
                     WIFI_AP_SSID, IP2STR(&info.ip));
        } else {
            ESP_LOGW(TAG, "Could not read AP IP address (%s)", esp_err_to_name(err));
        }
        if (callback) callback();
        break;
    }
    case WIFI_EVENT_AP_STOP:
        portENTER_CRITICAL(&status_lock);
        status.softap_available = false;
        portEXIT_CRITICAL(&status_lock);
        break;
    case WIFI_EVENT_AP_STACONNECTED:
        ESP_LOGI(TAG, "AP client connected");
        break;
    case WIFI_EVENT_AP_STADISCONNECTED:
        ESP_LOGI(TAG, "AP client disconnected");
        break;
#endif
#if WIFI_STA_ONLY
    case WIFI_EVENT_STA_CONNECTED: {
        const wifi_event_sta_connected_t *event = event_data;
        portENTER_CRITICAL(&status_lock);
        status.sta_associated = true;
        status.channel_compatible = event->channel == WIFI_AP_CHANNEL;
        portEXIT_CRITICAL(&status_lock);
        break;
    }
    case WIFI_EVENT_STA_START:
    case WIFI_EVENT_STA_DISCONNECTED: {
        if (event_id == WIFI_EVENT_STA_START) {
            ESP_LOGI(TAG, "Connecting to configured network");
        } else {
            const wifi_event_sta_disconnected_t *event = event_data;
            portENTER_CRITICAL(&status_lock);
            status.sta_associated = false;
            status.sta_has_ip = false;
            status.channel_compatible = false;
            portEXIT_CRITICAL(&status_lock);
            ESP_LOGI(TAG, "STA disconnected (reason %u), reconnecting", (unsigned)event->reason);
        }
        esp_err_t err = esp_wifi_connect();
        if (err != ESP_OK) ESP_LOGW(TAG, "STA connection request failed (%s)", esp_err_to_name(err));
        break;
    }
#endif
    }
}

static esp_err_t register_events(esp_netif_t *ap_netif)
{
    const int32_t events[] = {
#if WIFI_HAS_AP
        WIFI_EVENT_AP_START, WIFI_EVENT_AP_STOP, WIFI_EVENT_AP_STACONNECTED, WIFI_EVENT_AP_STADISCONNECTED,
#endif
#if WIFI_STA_ONLY
        WIFI_EVENT_STA_START, WIFI_EVENT_STA_CONNECTED, WIFI_EVENT_STA_DISCONNECTED,
#endif
    };
    for (size_t i = 0; i < sizeof(events) / sizeof(events[0]); i++) {
        esp_err_t err = esp_event_handler_register(WIFI_EVENT, events[i], wifi_event_handler, ap_netif);
        if (err != ESP_OK) return err;
    }
#if WIFI_STA_ONLY
    esp_err_t err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL);
    if (err != ESP_OK) return err;
    return esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, wifi_event_handler, NULL);
#else
    return ESP_OK;
#endif
}

bool wifi_configuration_available(void)
{
    return wifi_is_apsta() && vision_configuration_authorized() && wifi_get_status().provisioning_available;
}

bool wifi_configuration_poll(bool permitted, bool *success)
{
#if WIFI_EXTERNAL_STA
    portENTER_CRITICAL(&status_lock);
    const bool connected = status.sta_has_ip;
    const bool busy = protected_wifi_busy || status.scan == WIFI_SCAN_RUNNING ||
        status.sta_changing || status.profiles_busy ||
        (protected_operation == VISION_CONFIG_CONNECT && status.sta_requested && !status.sta_has_ip) ||
        cancellation_posted;
    const bool cancel = !permitted && busy && !cancellation_posted && !cancellation_delivered;
    if (cancel) cancellation_posted = true;
    if (!busy) {
        cancellation_posted = false;
        cancellation_delivered = false;
        *success = status.error == WIFI_NETWORK_OK;
        if (protected_operation == VISION_CONFIG_SCAN) *success = status.scan == WIFI_SCAN_READY;
        else if (protected_operation == VISION_CONFIG_CONNECT)
            *success = *success && connected && status.profile_result < WIFI_PROFILE_FULL;
        else if (protected_operation == VISION_CONFIG_DISCONNECT) *success = *success && !connected;
        else *success = status.profile_result < WIFI_PROFILE_FULL;
    }
    portEXIT_CRITICAL(&status_lock);
    if (cancel && esp_event_post(WIFI_EXTERNAL_EVENT, EXTERNAL_REVOKE, NULL, 0, 0) != ESP_OK) {
        portENTER_CRITICAL(&status_lock);
        cancellation_posted = false;
        portEXIT_CRITICAL(&status_lock);
    }
    return !busy;
#else
    (void)permitted;
    *success = false;
    return true;
#endif
}

bool wifi_is_apsta(void)
{
    return WIFI_OPERATION_MODE == WIFI_OPERATION_APSTA;
}

esp_err_t wifi_start(void)
{
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK) return err;

    err = esp_event_loop_create_default();
    if (err != ESP_OK) return err;

    esp_netif_t *ap_netif = NULL;
#if WIFI_HAS_AP
    ap_netif = esp_netif_create_default_wifi_ap();
    if (ap_netif == NULL) return ESP_FAIL;
#endif
#if WIFI_HAS_STA
    esp_netif_t *station = esp_netif_create_default_wifi_sta();
    if (station == NULL) return ESP_FAIL;
#if WIFI_EXTERNAL_STA
    sta_netif = station;
    softap_netif = ap_netif;
#endif
#endif

    wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&init_config);
    if (err != ESP_OK) return err;

    err = esp_wifi_set_mode(WIFI_NATIVE_MODE);
    if (err != ESP_OK) return err;

    wifi_config_t config;
#if WIFI_HAS_AP
#if WIFI_EXTERNAL_STA
    const uint8_t saved = vision_saved_channel(WIFI_AP_CHANNEL);
    wifi_country_t country;
    if (esp_wifi_get_country(&country) == ESP_OK &&
        saved >= country.schan && saved < country.schan + country.nchan)
        coordinated_channel = saved;
    portENTER_CRITICAL(&status_lock);
    status.machine_channel = coordinated_channel;
    portEXIT_CRITICAL(&status_lock);
#endif
    config = (wifi_config_t){ .ap = {
        .ssid = WIFI_AP_SSID,
        .ssid_len = sizeof(WIFI_AP_SSID) - 1,
        .password = WIFI_AP_PASSWORD,
        .channel = coordinated_channel,
        .authmode = WIFI_AUTH_WPA2_PSK,
        .ssid_hidden = 0,
        .max_connection = WIFI_AP_MAX_CONNECTIONS,
    } };
    err = esp_wifi_set_config(WIFI_IF_AP, &config);
    if (err != ESP_OK) return err;
#endif
#if WIFI_STA_ONLY
    config = (wifi_config_t){ .sta = {
        .ssid = WIFI_SSID,
        .password = WIFI_PASSWORD,
        .threshold.authmode = WIFI_AUTH_OPEN,
        .pmf_cfg = { .capable = true, .required = false },
    } };
    err = esp_wifi_set_config(WIFI_IF_STA, &config);
    if (err != ESP_OK) return err;
#endif

    err = register_events(ap_netif);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "Mode %s", WIFI_MODE_NAME);
    err = esp_wifi_start();
    if (err != ESP_OK) return err;
#if WIFI_EXTERNAL_STA
    err = esp_wifi_set_ps(WIFI_PS_NONE);
    if (err != ESP_OK) ESP_LOGW(TAG, "Low-latency STA configuration: %s", esp_err_to_name(err));
#endif
    portENTER_CRITICAL(&status_lock);
    status.initialized = true;
    portEXIT_CRITICAL(&status_lock);
#if WIFI_HAS_AP
    check_channel();
#endif
    return ESP_OK;
}

#if WIFI_EXTERNAL_STA
static uint8_t select_auto_profile(uint32_t cookie);
static void auto_progress(uint32_t cookie, vision_network_stage_t stage);
#endif

esp_err_t wifi_start_external_sta(void)
{
#if WIFI_EXTERNAL_STA
    if (!wifi_get_status().softap_available || sta_timer != NULL) return ESP_ERR_INVALID_STATE;

    if (psa_crypto_init() != PSA_SUCCESS) return ESP_FAIL;
    uint64_t boot;
    esp_fill_random(&boot, sizeof(boot));
    if (!boot) boot = 1;
    esp_fill_random(operation_salt, sizeof(operation_salt));

    // Keep the per-attempt BSSID and STA configuration out of NVS.
    esp_err_t err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK) return err;
    esp_timer_create_args_t timer = { .callback = timer_callback, .name = "sta_retry" };
    err = esp_timer_create(&timer, &sta_timer);
    if (err != ESP_OK) return err;

    const esp_event_base_t bases[] = { WIFI_EVENT, IP_EVENT, WIFI_EXTERNAL_EVENT };
    size_t registered = 0;
    for (; registered < sizeof(bases) / sizeof(bases[0]); registered++) {
        err = esp_event_handler_register(bases[registered], ESP_EVENT_ANY_ID, external_event_handler, NULL);
        if (err != ESP_OK) break;
    }
    if (err != ESP_OK) {
        while (registered > 0) {
            esp_event_handler_unregister(bases[--registered], ESP_EVENT_ANY_ID, external_event_handler);
        }
        esp_timer_delete(sta_timer);
        sta_timer = NULL;
        return err;
    }
    if (sizeof(WIFI_DIAGNOSTIC_HOST) > 1) {
        const esp_timer_create_args_t diagnostic = { .callback = probe_tick, .name = "sta_diagnostic" };
        esp_err_t probe_err = esp_timer_create(&diagnostic, &probe_timer);
        if (probe_err == ESP_OK) probe_err = esp_timer_start_periodic(probe_timer, US_PER_SECOND);
        if (probe_err != ESP_OK) {
            if (probe_timer) esp_timer_delete(probe_timer);
            probe_timer = NULL;
            ESP_LOGW(TAG, "Periodic diagnostics unavailable: %s", esp_err_to_name(probe_err));
        }
    }
    bool storage_started = xTaskCreate(profile_worker, "wifi_profiles", 4096, NULL, 2, &profile_task) == pdPASS;
    portENTER_CRITICAL(&status_lock);
    operation_boot = boot;
    status.provisioning_available = true;
    status.profiles_busy = storage_started;
    status.profile_result = storage_started ? WIFI_PROFILE_OK : WIFI_PROFILE_STORAGE_FAILED;
    profile_job.operation = PROFILE_LOAD;
    portEXIT_CRITICAL(&status_lock);
    if (storage_started) xTaskNotifyGive(profile_task);
    vision_bind_radio_owner(request_radio);
    vision_bind_auto_connect(auto_available, request_auto, wifi_configuration_poll, select_auto_profile, auto_progress);
    ESP_LOGI(TAG, "Wi-Fi provisioning ready on channel %u", coordinated_channel);
#elif WIFI_OPERATION_MODE == WIFI_OPERATION_APSTA
    ESP_LOGI(TAG, "External STA requires SoftAP listener binding");
#endif
    return ESP_OK;
}

esp_err_t wifi_request_scan(void)
{
#if WIFI_EXTERNAL_STA
    if (!vision_configuration_execution(VISION_CONFIG_SCAN)) return ESP_ERR_INVALID_STATE;
    portENTER_CRITICAL(&status_lock);
    bool ready = status.provisioning_available && status.softap_available;
    bool busy = status.scan == WIFI_SCAN_RUNNING || status.sta_changing || status.profiles_busy;
    if (ready && !busy) {
        protected_operation = VISION_CONFIG_SCAN;
        status.scan = WIFI_SCAN_RUNNING;
    }
    portEXIT_CRITICAL(&status_lock);
    if (!ready || busy) return ESP_ERR_INVALID_STATE;

    esp_err_t err = esp_event_post(WIFI_EXTERNAL_EVENT, EXTERNAL_SCAN, NULL, 0, 0);
    if (err != ESP_OK) publish_scan(WIFI_SCAN_FAILED, 0);
    return err;
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

size_t wifi_get_scan_results(wifi_network_t results[WIFI_NETWORK_LIMIT])
{
#if WIFI_EXTERNAL_STA
    portENTER_CRITICAL(&status_lock);
    size_t count = status.scan == WIFI_SCAN_READY && esp_timer_get_time() - scan_ready_at < scan_freshness_us ? scan_count : 0;
    memcpy(results, scan_results, count * sizeof(*results));
    portEXIT_CRITICAL(&status_lock);
    return count;
#else
    return 0;
#endif
}

#if WIFI_EXTERNAL_STA
static esp_err_t post_change(void)
{
    esp_err_t err = esp_event_post(WIFI_EXTERNAL_EVENT, EXTERNAL_CHANGE, NULL, 0, 0);
    if (err != ESP_OK) {
        portENTER_CRITICAL(&status_lock);
        clear_pending_credentials();
        status.sta_changing = false;
        portEXIT_CRITICAL(&status_lock);
    }
    return err;
}
#endif

static esp_err_t request_connection(const uint8_t bssid[6], const char *hidden_ssid, const char *password,
                                    bool remember, wifi_enterprise_t **enterprise, wifi_network_error_t *error)
{
#if WIFI_EXTERNAL_STA
    if (!vision_configuration_execution(VISION_CONFIG_CONNECT)) return ESP_ERR_INVALID_STATE;
    *error = WIFI_NETWORK_OK;
    size_t hidden_length = hidden_ssid ? strnlen(hidden_ssid, WIFI_SSID_LIMIT + 1) : 0;
    if (hidden_length > WIFI_SSID_LIMIT) return ESP_ERR_INVALID_ARG;

    portENTER_CRITICAL(&status_lock);
    if (!status.provisioning_available || !status.softap_available ||
        status.sta_changing || status.profiles_busy || status.scan == WIFI_SCAN_RUNNING) {
        portEXIT_CRITICAL(&status_lock);
        return ESP_ERR_INVALID_STATE;
    }
    wifi_network_t *selected = NULL;
    if (status.scan == WIFI_SCAN_READY && esp_timer_get_time() - scan_ready_at < scan_freshness_us) {
        for (size_t i = 0; i < scan_count; i++) {
            if (!memcmp(bssid, scan_results[i].bssid, sizeof(scan_results[i].bssid))) {
                selected = &scan_results[i];
                break;
            }
        }
    }
    if (!selected) {
        portEXIT_CRITICAL(&status_lock);
        return ESP_ERR_NOT_FOUND;
    }
    if (selected->channel != status.machine_channel) *error = WIFI_NETWORK_CHANNEL;
    const bool eap = wifi_security_enterprise(selected->security);
    if ((!eap && !wifi_security_supported(selected->security)) || (eap && (!enterprise || !*enterprise)))
        *error = WIFI_NETWORK_SECURITY;
    bool hidden = !selected->ssid[0];
    const bool valid = eap ? !remember && !password[0] && enterprise && wifi_enterprise_valid(*enterprise)
                           : (!enterprise || !*enterprise) && wifi_profile_valid_password(password, selected->security);
    if (*error != WIFI_NETWORK_OK || hidden != (hidden_length != 0) || !valid) {
        portEXIT_CRITICAL(&status_lock);
        return ESP_ERR_INVALID_ARG;
    }
    memcpy(pending_credentials.ssid, hidden ? hidden_ssid : selected->ssid,
           hidden ? hidden_length : strlen(selected->ssid));
    memcpy(pending_credentials.password, password, strlen(password));
    memcpy(pending_credentials.bssid, bssid, sizeof(pending_credentials.bssid));
    pending_credentials.bssid_set = true;
    pending_credentials.hidden = hidden;
    pending_credentials.security = selected->security;
    pending_credentials.remember = remember;
    if (eap) {
        pending_credentials.enterprise = *enterprise;
        *enterprise = NULL;
    }
    status.profile_result = WIFI_PROFILE_OK;
    if (remember) pending_credentials.profile_id = wifi_profiles_find(pending_credentials.ssid, selected->security, NULL);
    protected_operation = VISION_CONFIG_CONNECT;
    status.sta_changing = true;
    portEXIT_CRITICAL(&status_lock);
    return post_change();
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

esp_err_t wifi_request_connection(const uint8_t bssid[6], const char *hidden_ssid,
                                 const char *password, bool remember, wifi_network_error_t *error)
{
    return request_connection(bssid, hidden_ssid, password, remember, NULL, error);
}

esp_err_t wifi_request_disconnect(void)
{
#if WIFI_EXTERNAL_STA
    if (!vision_configuration_execution(VISION_CONFIG_DISCONNECT)) return ESP_ERR_INVALID_STATE;
    portENTER_CRITICAL(&status_lock);
    bool ready = status.provisioning_available && status.softap_available &&
                 !status.sta_changing && !status.profiles_busy && status.scan != WIFI_SCAN_RUNNING;
    if (ready) {
        protected_operation = VISION_CONFIG_DISCONNECT;
        auto_suppressed = true;
        status.sta_changing = true;
    }
    portEXIT_CRITICAL(&status_lock);
    return ready ? post_change() : ESP_ERR_INVALID_STATE;
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

size_t wifi_get_profiles(wifi_profile_info_t results[WIFI_PROFILE_LIMIT], bool *automatic, uint32_t *last)
{
#if WIFI_EXTERNAL_STA
    return wifi_profiles_list(results, automatic, last);
#else
    *automatic = false;
    *last = 0;
    return 0;
#endif
}

static esp_err_t request_profile_connection(uint32_t id, const uint8_t *hint)
{
#if WIFI_EXTERNAL_STA
    if (!vision_configuration_execution(VISION_CONFIG_CONNECT)) return ESP_ERR_INVALID_STATE;
    portENTER_CRITICAL(&status_lock);
    bool ready = status.provisioning_available && status.softap_available && status.profiles_available &&
                 !status.sta_changing && !status.profiles_busy && status.scan != WIFI_SCAN_RUNNING;
    wifi_profile_t saved = {0};
    bool found = ready && wifi_profiles_get(id, &saved);
    if (found) {
        protected_operation = VISION_CONFIG_CONNECT;
        use_saved_credentials(&pending_credentials, &saved);
        if (hint) {
            memcpy(pending_credentials.bssid, hint, sizeof(pending_credentials.bssid));
            pending_credentials.bssid_set = true;
        }
        status.profile_result = WIFI_PROFILE_OK;
        status.sta_changing = true;
    }
    portEXIT_CRITICAL(&status_lock);
    explicit_bzero(&saved, sizeof(saved));
    if (!ready) return ESP_ERR_INVALID_STATE;
    return found ? post_change() : ESP_ERR_NOT_FOUND;
#else
    (void)id; (void)hint;
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

esp_err_t wifi_request_profile_connection(uint32_t id)
{
    return request_profile_connection(id, NULL);
}

#if WIFI_EXTERNAL_STA
static esp_err_t request_profile_change(profile_operation_t operation, uint32_t id, bool enabled)
{
    if (!vision_configuration_execution(VISION_CONFIG_MUTATION)) return ESP_ERR_INVALID_STATE;
    portENTER_CRITICAL(&status_lock);
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (status.softap_available && status.profiles_available && !status.profiles_busy &&
        !status.sta_changing && status.scan != WIFI_SCAN_RUNNING) {
        if (operation == PROFILE_FORGET && !wifi_profiles_get(id, NULL)) err = ESP_ERR_NOT_FOUND;
        else if (reserve_storage(operation, id, enabled)) {
            protected_operation = VISION_CONFIG_MUTATION;
            err = ESP_OK;
        }
    }
    portEXIT_CRITICAL(&status_lock);
    if (err == ESP_OK) xTaskNotifyGive(profile_task);
    return err;
}
#endif

esp_err_t wifi_request_forget_profile(uint32_t id)
{
#if WIFI_EXTERNAL_STA
    return request_profile_change(PROFILE_FORGET, id, false);
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

esp_err_t wifi_request_auto_connect(bool enabled)
{
#if WIFI_EXTERNAL_STA
    return request_profile_change(PROFILE_AUTO, 0, enabled);
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

#if WIFI_EXTERNAL_STA
static const char *operation_error(wifi_network_error_t error)
{
    switch (error) {
    case WIFI_NETWORK_AUTH: return "authentication";
    case WIFI_NETWORK_AUTH_EXPIRED: return "authentication_expired";
    case WIFI_NETWORK_CHANNEL: return "channel";
    case WIFI_NETWORK_SECURITY: return "security";
    case WIFI_NETWORK_SUBNET: return "subnet_overlap";
    case WIFI_NETWORK_DHCP: return "dhcp";
    case WIFI_NETWORK_UNAVAILABLE: return "network_unavailable";
    case WIFI_NETWORK_RECOVERY: return "driver_recovery";
    case WIFI_NETWORK_ASSOC_TIMEOUT: return "association_timeout";
    case WIFI_NETWORK_BSSID: return "bssid_mismatch";
    case WIFI_NETWORK_FAILED: return "driver_failure";
    default: return NULL;
    }
}

static bool operation_connects(wifi_operation_type_t type)
{
    return type == WIFI_OP_CONNECT || type == WIFI_OP_PROFILE_CONNECT;
}

static void expire_operation(int64_t now)
{
    if (!operation.live && operation.view.serial && now >= operation.expires) {
        operation.view = (wifi_operation_view_t){0};
        explicit_bzero(operation.digest, sizeof(operation.digest));
    }
    if (recent_operation.view.serial && now >= recent_operation.expires)
        explicit_bzero(&recent_operation, sizeof(recent_operation));
}

// The caller holds status_lock. Selection and profile lookups only read published data.
static bool validate_operation(const wifi_operation_request_t *request, wifi_operation_view_t *view,
                               wifi_network_error_t *error)
{
    if (request->type == WIFI_OP_CONNECT) {
        const bool fresh = status.scan == WIFI_SCAN_READY && esp_timer_get_time() - scan_ready_at < scan_freshness_us;
        if (!fresh && status.scan == WIFI_SCAN_READY) {
            *error = WIFI_NETWORK_SCAN_STALE;
            return false;
        }
        for (size_t i = 0; fresh && i < scan_count; ++i) {
            const wifi_network_t *network = &scan_results[i];
            if (memcmp(request->bssid, network->bssid, sizeof(network->bssid))) continue;
            const bool hidden = !network->ssid[0];
            if (hidden != !!request->ssid[0]) return false;
            const bool enterprise = wifi_security_enterprise(network->security);
            if (!wifi_security_supported(network->security)
#if CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT
                && !enterprise
#endif
            ) {
                *error = WIFI_NETWORK_SECURITY;
                return false;
            }
            if (enterprise) {
                if (request->option || request->password[0] || !wifi_enterprise_valid(request->enterprise)) return false;
            } else if (request->enterprise || !wifi_profile_valid_password(request->password, network->security)) {
                return false;
            }
            if (!vision_network_channel_allowed(network->channel)) {
                *error = WIFI_NETWORK_CHANNEL;
                return false;
            }
            view->target = network->channel;
            strcpy(view->ssid, hidden ? request->ssid : network->ssid);
            return true;
        }
        *error = WIFI_NETWORK_UNAVAILABLE;
        return false;
    }
    if (request->type == WIFI_OP_PROFILE_CONNECT || request->type == WIFI_OP_FORGET) {
        wifi_profile_t saved = {0};
        const bool found = wifi_profiles_get(request->profile_id,
            request->type == WIFI_OP_PROFILE_CONNECT ? &saved : NULL);
        if (found && request->type == WIFI_OP_PROFILE_CONNECT) strcpy(view->ssid, saved.info.ssid);
        explicit_bzero(&saved, sizeof(saved));
        return found;
    }
    return true;
}

static uint8_t select_auto_profile(uint32_t cookie)
{
    (void)cookie;
    uint32_t last = 0;
    wifi_profiles_list(NULL, NULL, &last);
    portENTER_CRITICAL(&status_lock);
    const wifi_network_t *best = NULL;
    automatic_profile = 0;
    if (!auto_suppressed && status.scan == WIFI_SCAN_READY) {
        for (size_t i = 0; i < scan_count; ++i) {
            const wifi_network_t *ap = &scan_results[i];
            if (!wifi_security_supported(ap->security) || !vision_network_channel_allowed(ap->channel)) continue;
            const uint32_t id = wifi_profiles_find(ap->ssid, ap->security, ap->bssid);
            if (!id || known_id(failed_ids, id) || known_id(auth_failed_ids, id)) continue;
            const int rank = 2 * (ap->channel == status.machine_channel) + (id == last);
            const int best_rank = best ? 2 * (best->channel == status.machine_channel) + (automatic_profile == last) : -1;
            if (rank > best_rank || (rank == best_rank &&
                (ap->rssi > best->rssi || (ap->rssi == best->rssi && memcmp(ap->bssid, best->bssid, 6) < 0)))) {
                best = ap;
                automatic_profile = id;
            }
        }
    }
    const uint8_t target = best ? best->channel : 0;
    if (best) memcpy(automatic_hint, best->bssid, sizeof(automatic_hint));
    else memset(failed_ids, 0, sizeof(failed_ids));
    status.automatic_target = target;
    portEXIT_CRITICAL(&status_lock);
    return target;
}

static void auto_progress(uint32_t cookie, vision_network_stage_t stage)
{
    (void)cookie;
    const char *state;
    if (stage == VISION_NETWORK_COMPLETE) state = "connected";
    else if (stage >= VISION_NETWORK_FAILED) state = "backoff";
    else if (stage == VISION_NETWORK_SWITCHING) state = "switching_channel";
    else if (stage == VISION_NETWORK_RECOVERING) state = "recovering";
    else if (stage == VISION_NETWORK_EXECUTING) state = automatic_profile ? "connecting" : "scanning";
    else state = "authorizing";
    portENTER_CRITICAL(&status_lock);
    status.automatic_state = state;
    if (stage >= VISION_NETWORK_COMPLETE) status.automatic_target = 0;
    portEXIT_CRITICAL(&status_lock);
    ESP_LOGI(TAG, "Automatic networking: %s", state);
}

static uint8_t choose_profile_channel(uint32_t serial)
{
    wifi_profile_t saved = {0};
    uint8_t target = 0;
    const uint8_t empty[6] = {0};
    portENTER_CRITICAL(&status_lock);
    if (operation.live && operation.view.serial == serial && status.scan == WIFI_SCAN_READY &&
        wifi_profiles_get(operation.queued.profile_id, &saved)) {
        const bool hidden = memcmp(saved.hidden_bssid, empty, sizeof(empty)) != 0;
        const wifi_network_t *best = NULL;
        for (size_t i = 0; i < scan_count; ++i) {
            const wifi_network_t *candidate = &scan_results[i];
            if (candidate->security != saved.info.security || !vision_network_channel_allowed(candidate->channel))
                continue;
            const bool matches = strncmp(candidate->ssid, saved.info.ssid, WIFI_SSID_LIMIT) == 0 ||
                (hidden && !candidate->ssid[0] && !memcmp(candidate->bssid, saved.hidden_bssid, sizeof(empty)));
            if (matches && (!best || candidate->rssi > best->rssi ||
                (candidate->rssi == best->rssi && memcmp(candidate->bssid, best->bssid, sizeof(empty)) < 0)))
                best = candidate;
        }
        if (best) {
            target = operation.view.target = best->channel;
            memcpy(operation.profile_hint, best->bssid, sizeof(operation.profile_hint));
        }
    }
    if (!target) operation.view.error = "network_unavailable";
    portEXIT_CRITICAL(&status_lock);
    explicit_bzero(&saved, sizeof(saved));
    return target;
}

static esp_err_t start_operation(uint32_t serial)
{
    portENTER_CRITICAL(&status_lock);
    const bool valid = operation.live && operation.view.serial == serial;
    wifi_operation_request_t request = {0};
    uint8_t hint[6];
    const bool discover = valid && operation.queued.type == WIFI_OP_PROFILE_CONNECT && !operation.view.target;
    if (valid && !discover) {
        request = operation.queued;
        memcpy(hint, operation.profile_hint, sizeof(hint));
        operation.queued.enterprise = NULL;
        clear_queued_operation();
    }
    portEXIT_CRITICAL(&status_lock);
    if (!valid) return ESP_ERR_INVALID_STATE;
    if (discover) return wifi_request_scan();

    wifi_network_error_t error = WIFI_NETWORK_OK;
    esp_err_t result = ESP_ERR_INVALID_ARG;
    switch (request.type) {
    case WIFI_OP_SCAN: result = wifi_request_scan(); break;
    case WIFI_OP_CONNECT:
        result = request_connection(request.bssid, request.ssid[0] ? request.ssid : NULL,
                                    request.password, request.option, &request.enterprise, &error);
        break;
    case WIFI_OP_DISCONNECT: result = wifi_request_disconnect(); break;
    case WIFI_OP_PROFILE_CONNECT: result = request_profile_connection(request.profile_id, hint); break;
    case WIFI_OP_FORGET: result = wifi_request_forget_profile(request.profile_id); break;
    case WIFI_OP_AUTO: result = wifi_request_auto_connect(request.option); break;
    }
    release_enterprise(&request.enterprise);
    explicit_bzero(&request, sizeof(request));
    if (result != ESP_OK) {
        portENTER_CRITICAL(&status_lock);
        operation.view.error = error != WIFI_NETWORK_OK ? operation_error(error) :
            result == ESP_ERR_NOT_FOUND ? "network_unavailable" : "execution_unavailable";
        portEXIT_CRITICAL(&status_lock);
    }
    return result;
}

static bool poll_operation(bool permitted, bool *success)
{
    if (!wifi_configuration_poll(permitted, success)) return false;
    portENTER_CRITICAL(&status_lock);
    const wifi_operation_type_t type = operation.view.type;
    if (type == WIFI_OP_PROFILE_CONNECT && !operation.view.target) {
        if (!*success) operation.view.error = "scan_failed";
    } else if (operation_connects(type)) {
        operation.view.ip_ready = status.sta_has_ip;
        operation.view.profile_failed = status.profile_result >= WIFI_PROFILE_FULL;
        if (!status.sta_has_ip) operation.view.error = operation_error(status.error);
        else if (operation.view.profile_failed) operation.view.error = "profile_save_failed";
    } else if (!*success) {
        operation.view.error = type == WIFI_OP_SCAN ? "scan_failed" :
            type == WIFI_OP_DISCONNECT ? operation_error(status.error) : "profile_update_failed";
    }
    portEXIT_CRITICAL(&status_lock);
    return true;
}

static void operation_progress(uint32_t serial, vision_network_stage_t stage)
{
    static const char *const states[] = {
        "queued", "authorizing", "preparing", "switching_channel", "synchronizing", "executing",
        "finalizing", "recovering", "completed", "failed", "cancelled", "failed", "failed", "failed"
    };
    portENTER_CRITICAL(&status_lock);
    if (!operation.live || operation.view.serial != serial) {
        portEXIT_CRITICAL(&status_lock);
        return;
    }
    wifi_operation_view_t *view = &operation.view;
    view->state = states[stage];
    if (stage >= VISION_NETWORK_COMPLETE) {
        view->terminal = true;
        operation.live = false;
        operation.expires = esp_timer_get_time() + terminal_retention_us;
        clear_queued_operation();
        if (stage == VISION_NETWORK_COMPLETE) view->error = NULL;
        else if (stage == VISION_NETWORK_CANCELLED) view->error = "authorization_revoked";
        else if (stage == VISION_NETWORK_HANDOFF_FAILED) view->error = "handoff_unavailable";
        else if (stage == VISION_NETWORK_ADMISSION_TIMEOUT) view->error = "admission_timeout";
        else if (stage == VISION_NETWORK_COORDINATION_FAILED) view->error = "coordination_unconfirmed";
        else if (stage == VISION_NETWORK_FAILED && !view->error) view->error = "operation_failed";
        if (view->ip_ready && (stage == VISION_NETWORK_COMPLETE ||
                              (stage == VISION_NETWORK_FAILED && view->profile_failed)))
            view->state = "connected";
    } else if (stage == VISION_NETWORK_RECOVERING) {
        clear_queued_operation();
        view->error = "awaiting_safe_recovery";
    }
    const wifi_operation_view_t logged = *view;
    portEXIT_CRITICAL(&status_lock);
    ESP_LOGI("NetworkOperation", "id=%lu stage=%s target=%u%s%s", (unsigned long)serial,
             logged.state, (unsigned)logged.target, logged.error ? " reason=" : "", logged.error ? logged.error : "");
}

// Hash canonical fields, with a private boot salt, so completed operations never retain credentials.
static bool fingerprint_operation(const wifi_operation_request_t *r, uint8_t digest[32])
{
    uint8_t input[16 + 2 + 4 + 6 + WIFI_SSID_LIMIT + 1 + WIFI_PASSWORD_LIMIT + 1 + 32] = {0};
    size_t offset = 0, length = 0;
    memcpy(input, operation_salt, sizeof(operation_salt));
    offset += sizeof(operation_salt);
    input[offset++] = r->type;
    input[offset++] = r->option;
    memcpy(input + offset, &r->profile_id, sizeof(r->profile_id));
    offset += sizeof(r->profile_id);
    memcpy(input + offset, r->bssid, sizeof(r->bssid));
    offset += sizeof(r->bssid);
    memcpy(input + offset, r->ssid, sizeof(r->ssid));
    offset += sizeof(r->ssid);
    memcpy(input + offset, r->password, sizeof(r->password));
    offset += sizeof(r->password);
    if (r->enterprise &&
        (psa_hash_compute(PSA_ALG_SHA_256, (const uint8_t *)r->enterprise, sizeof(*r->enterprise),
                          input + offset, 32, &length) != PSA_SUCCESS || length != 32)) {
        explicit_bzero(input, sizeof(input));
        return false;
    }
    const bool ok = psa_hash_compute(PSA_ALG_SHA_256, input, sizeof(input), digest, 32, &length) == PSA_SUCCESS &&
                    length == 32;
    explicit_bzero(input, sizeof(input));
    return ok;
}
#endif

wifi_admission_t wifi_operation_admit(uint64_t boot, uint32_t serial,
    const wifi_operation_request_t *request, wifi_network_error_t *error)
{
#if WIFI_EXTERNAL_STA
    *error = WIFI_NETWORK_OK;
    if ((unsigned)request->type > WIFI_OP_AUTO) return WIFI_INVALID;
    if (request->enterprise && (request->type != WIFI_OP_CONNECT || !wifi_enterprise_valid(request->enterprise)))
        return WIFI_INVALID;
#if CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT
    if (request->enterprise && !enterprise_pem_parses(request->enterprise)) return WIFI_INVALID;
#endif
    portENTER_CRITICAL(&status_lock);
    const uint64_t current_boot = operation_boot;
    portEXIT_CRITICAL(&status_lock);
    if (!current_boot) return WIFI_UNAVAILABLE;
    if (!serial || boot != current_boot) return WIFI_STALE_ID;
    uint8_t digest[32];
    if (!fingerprint_operation(request, digest)) return WIFI_UNAVAILABLE;
    const bool authorized = vision_configuration_authorized();
    const bool automatic_owner = vision_network_automatic_active();
    wifi_enterprise_t *secret = NULL;
    if (request->enterprise && authorized) {
        secret = malloc(sizeof(*secret));
        if (!secret) {
            explicit_bzero(digest, sizeof(digest));
            return WIFI_UNAVAILABLE;
        }
        *secret = *request->enterprise;
    }
    const int64_t now = esp_timer_get_time();
    wifi_admission_t result = WIFI_BUSY;
    wifi_operation_view_t view = { .serial = serial, .type = request->type, .state = "queued" };
    static const vision_configuration_operation_t types[] = {
        VISION_CONFIG_SCAN, VISION_CONFIG_CONNECT, VISION_CONFIG_DISCONNECT,
        VISION_CONFIG_SCAN, VISION_CONFIG_MUTATION, VISION_CONFIG_MUTATION
    };
    portENTER_CRITICAL(&status_lock);
    expire_operation(now);
    if (operation.view.serial == serial) {
        result = memcmp(digest, operation.digest, sizeof(digest)) ? WIFI_ID_CONFLICT : WIFI_DUPLICATE;
    } else if (recent_operation.view.serial == serial) {
        result = memcmp(digest, recent_operation.digest, sizeof(digest)) ? WIFI_ID_CONFLICT : WIFI_DUPLICATE;
    } else if (operation_serial >= UINT32_MAX - 1 || serial != operation_serial + 1) {
        result = WIFI_STALE_ID;
    } else if (!authorized) {
        result = WIFI_UNAUTHORIZED;
    } else if (!status.provisioning_available || !status.softap_available ||
               ((request->type >= WIFI_OP_PROFILE_CONNECT || (request->type == WIFI_OP_CONNECT && request->option)) &&
                !status.profiles_available)) {
        result = WIFI_UNAVAILABLE;
    } else if (!operation.live && (automatic_owner ||
               (!protected_wifi_busy && !status.sta_changing && !status.profiles_busy && status.scan != WIFI_SCAN_RUNNING))) {
        if (!validate_operation(request, &view, error)) {
            result = WIFI_INVALID;
        } else if (vision_network_reserve(serial, types[request->type], view.target,
                                          start_operation, poll_operation, operation_progress,
                                          request->type == WIFI_OP_PROFILE_CONNECT ? choose_profile_channel : NULL)) {
            if (operation.view.serial) {
                recent_operation.view = operation.view;
                memcpy(recent_operation.digest, operation.digest, sizeof(operation.digest));
                recent_operation.expires = operation.expires;
            }
            operation_serial = serial;
            operation.view = view;
            operation.queued = *request;
            operation.queued.enterprise = secret;
            secret = NULL;
            memcpy(operation.digest, digest, sizeof(digest));
            operation.live = true;
            result = WIFI_ADMITTED;
        }
    }
    portEXIT_CRITICAL(&status_lock);
    release_enterprise(&secret);
    explicit_bzero(digest, sizeof(digest));
    if (result == WIFI_ADMITTED)
        ESP_LOGI("NetworkOperation", "id=%lu admitted type=%u target=%u", (unsigned long)serial,
                 (unsigned)view.type, (unsigned)view.target);
    return result;
#else
    (void)boot; (void)serial; (void)request; (void)error;
    return WIFI_UNAVAILABLE;
#endif
}

wifi_operations_t wifi_operations_get(void)
{
    wifi_operations_t result = {0};
#if WIFI_EXTERNAL_STA
    portENTER_CRITICAL(&status_lock);
    expire_operation(esp_timer_get_time());
    result.boot = operation_boot;
    result.next = operation_serial >= UINT32_MAX - 1 ? 0 : operation_serial + 1;
    result.operation = operation.view;
    result.recent = recent_operation.view;
    wifi_operation_view_t *view = &result.operation;
    if (operation.live && !strcmp(view->state, "executing")) {
        if (status.profiles_busy) view->state = operation_connects(view->type) ? "saving_profile" : "saving_preferences";
        else if (view->type == WIFI_OP_SCAN || observed_sta == SCANNING) view->state = "searching";
        else if (observed_sta == CONNECTING) view->state = "associating";
        else if (observed_sta == ASSOCIATED) view->state = "waiting_for_ip";
        else if (observed_sta == DISCONNECTING || view->type == WIFI_OP_DISCONNECT) view->state = "disconnecting";
        if (operation_connects(view->type)) view->ip_ready = status.sta_has_ip && observed_sta == ONLINE && !status.sta_changing;
    }
    portEXIT_CRITICAL(&status_lock);
#endif
    return result;
}

void wifi_operation_release(uint32_t serial, bool execute)
{
#if WIFI_EXTERNAL_STA
    ESP_LOGI("NetworkOperation", "id=%lu HTTP handoff %s", (unsigned long)serial, execute ? "released" : "failed");
    vision_network_release(serial, execute);
#else
    (void)serial; (void)execute;
#endif
}
