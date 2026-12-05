#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

// Start the configured Wi-Fi interfaces. Router association is asynchronous when enabled.
esp_err_t wifi_start(void);

bool wifi_is_apsta(void);
bool wifi_configuration_available(void);
bool wifi_configuration_poll(bool permitted, bool *success);

// Run once after the SoftAP network interface is ready.
void wifi_on_ap_ready(void (*callback)(void));

// Enable provisioning after local services start in APSTA mode.
esp_err_t wifi_start_external_sta(void);

enum { WIFI_NETWORK_LIMIT = 20, WIFI_SSID_LIMIT = 32, WIFI_PASSWORD_LIMIT = 64 };
#define WIFI_PROFILE_LIMIT 10

typedef enum {
    WIFI_SECURITY_UNSUPPORTED, WIFI_SECURITY_OPEN, WIFI_SECURITY_WEP, WIFI_SECURITY_WPA,
    WIFI_SECURITY_WPA_WPA2, WIFI_SECURITY_OWE, WIFI_SECURITY_WAPI, WIFI_SECURITY_ENTERPRISE,
    // These values are also stored in profile format v1.
    WIFI_SECURITY_WPA2 = 8, WIFI_SECURITY_WPA3 = 9, WIFI_SECURITY_TRANSITION = 10,
    WIFI_SECURITY_WPA3_ENTERPRISE = 11
} wifi_security_t;

static inline bool wifi_security_supported(wifi_security_t security)
{
    switch (security) {
    case WIFI_SECURITY_OPEN: case WIFI_SECURITY_WEP: case WIFI_SECURITY_WPA:
    case WIFI_SECURITY_WPA_WPA2: case WIFI_SECURITY_OWE: case WIFI_SECURITY_WPA2:
    case WIFI_SECURITY_WPA3: case WIFI_SECURITY_TRANSITION:
        return true;
    default:
        return false;
    }
}

static inline bool wifi_security_enterprise(wifi_security_t security)
{
    return security == WIFI_SECURITY_ENTERPRISE || security == WIFI_SECURITY_WPA3_ENTERPRISE;
}

static inline bool wifi_security_needs_password(wifi_security_t security)
{
    return security != WIFI_SECURITY_OPEN && security != WIFI_SECURITY_OWE;
}

typedef enum {
    WIFI_SCAN_IDLE, WIFI_SCAN_RUNNING, WIFI_SCAN_READY, WIFI_SCAN_FAILED, WIFI_SCAN_BUSY
} wifi_scan_status_t;

typedef enum {
    WIFI_NETWORK_OK, WIFI_NETWORK_AUTH, WIFI_NETWORK_CHANNEL, WIFI_NETWORK_SECURITY,
    WIFI_NETWORK_SUBNET, WIFI_NETWORK_DHCP, WIFI_NETWORK_UNAVAILABLE,
    WIFI_NETWORK_FAILED, WIFI_NETWORK_RECOVERY, WIFI_NETWORK_ASSOC_TIMEOUT, WIFI_NETWORK_BSSID,
    WIFI_NETWORK_AUTH_EXPIRED, WIFI_NETWORK_SCAN_STALE
} wifi_network_error_t;

typedef struct {
    char ssid[WIFI_SSID_LIMIT + 1];
    uint8_t bssid[6];
    uint8_t channel;
    int8_t rssi;
    wifi_security_t security;
} wifi_network_t;

typedef struct {
    uint32_t id;
    char ssid[WIFI_SSID_LIMIT + 1];
    wifi_security_t security;
} wifi_profile_info_t;

typedef enum {
    WIFI_PROFILE_OK, WIFI_PROFILE_SAVED, WIFI_PROFILE_UPDATED, WIFI_PROFILE_FORGOTTEN,
    WIFI_PROFILE_PREFERENCE, WIFI_PROFILE_FULL, WIFI_PROFILE_SAVE_FAILED, WIFI_PROFILE_STORAGE_FAILED
} wifi_profile_result_t;

typedef struct {
    bool initialized;
    bool softap_available;
    bool sta_associated;
    bool sta_has_ip;
    bool channel_compatible;
    bool internet_verified;
    const char *internet_state;
    const char *automatic_state;
    uint8_t automatic_target;
    bool provisioning_available;
    bool sta_requested;
    bool sta_changing;
    uint8_t channel;
    uint8_t machine_channel;
    int8_t sta_rssi;
    uint32_t sta_ip; // Network byte order, zero before DHCP.
    char sta_ssid[WIFI_SSID_LIMIT + 1];
    wifi_scan_status_t scan;
    wifi_network_error_t error;
    bool profiles_available;
    bool profiles_busy;
    uint32_t profiles_revision;
    uint32_t active_profile;
    wifi_profile_result_t profile_result;
} wifi_status_t;

typedef enum {
    WIFI_OP_SCAN, WIFI_OP_CONNECT, WIFI_OP_DISCONNECT, WIFI_OP_PROFILE_CONNECT,
    WIFI_OP_FORGET, WIFI_OP_AUTO
} wifi_operation_type_t;

enum { WIFI_EAP_TEXT_LIMIT = 127, WIFI_EAP_DOMAIN_LIMIT = 253, WIFI_EAP_PEM_LIMIT = 4095 };
typedef enum { WIFI_EAP_NONE, WIFI_EAP_PEAP, WIFI_EAP_TTLS, WIFI_EAP_TLS } wifi_eap_method_t;
typedef enum { WIFI_EAP_INNER_NONE, WIFI_EAP_MSCHAPV2, WIFI_EAP_MSCHAP, WIFI_EAP_PAP, WIFI_EAP_CHAP } wifi_eap_inner_t;

typedef struct {
    wifi_eap_method_t method;
    wifi_eap_inner_t inner;
    uint32_t clock_seconds;
    char identity[WIFI_EAP_TEXT_LIMIT + 1];
    char username[WIFI_EAP_TEXT_LIMIT + 1];
    char password[WIFI_EAP_TEXT_LIMIT + 1];
    char server[WIFI_EAP_DOMAIN_LIMIT + 1];
    char ca[WIFI_EAP_PEM_LIMIT + 1];
    char certificate[WIFI_EAP_PEM_LIMIT + 1];
    char key[WIFI_EAP_PEM_LIMIT + 1];
} wifi_enterprise_t;

bool wifi_enterprise_valid(const wifi_enterprise_t *eap);

typedef struct {
    wifi_operation_type_t type;
    uint32_t profile_id;
    bool option; // Remember for Connect, automatic for Preferences.
    uint8_t bssid[6];
    char ssid[WIFI_SSID_LIMIT + 1];
    char password[WIFI_PASSWORD_LIMIT + 1];
    wifi_enterprise_t *enterprise; // Borrowed by admission; an admitted operation owns its own copy.
} wifi_operation_request_t;

typedef enum {
    WIFI_ADMITTED, WIFI_DUPLICATE, WIFI_INVALID, WIFI_UNAUTHORIZED, WIFI_BUSY,
    WIFI_STALE_ID, WIFI_ID_CONFLICT, WIFI_UNAVAILABLE
} wifi_admission_t;

typedef struct {
    uint32_t serial;
    wifi_operation_type_t type;
    const char *state, *error;
    char ssid[WIFI_SSID_LIMIT + 1];
    uint8_t target;
    bool terminal, ip_ready, profile_failed;
} wifi_operation_view_t;

typedef struct {
    uint64_t boot;
    uint32_t next;
    wifi_operation_view_t operation, recent;
} wifi_operations_t;

wifi_operations_t wifi_operations_get(void);
wifi_admission_t wifi_operation_admit(uint64_t boot, uint32_t serial,
    const wifi_operation_request_t *request, wifi_network_error_t *error);
void wifi_operation_release(uint32_t serial, bool execute);

// Read one coherent snapshot. A successful optional probe is reported for up to 90 seconds.
wifi_status_t wifi_get_status(void);

esp_err_t wifi_request_scan(void);
size_t wifi_get_scan_results(wifi_network_t results[WIFI_NETWORK_LIMIT]);
// Use the SSID from the scan. hidden_ssid supplies the name only for an unnamed BSSID.
esp_err_t wifi_request_connection(const uint8_t bssid[6], const char *hidden_ssid,
                                 const char *password, bool remember, wifi_network_error_t *error);
esp_err_t wifi_request_disconnect(void);
size_t wifi_get_profiles(wifi_profile_info_t results[WIFI_PROFILE_LIMIT], bool *automatic, uint32_t *last);
esp_err_t wifi_request_profile_connection(uint32_t id);
esp_err_t wifi_request_forget_profile(uint32_t id);
esp_err_t wifi_request_auto_connect(bool enabled);
