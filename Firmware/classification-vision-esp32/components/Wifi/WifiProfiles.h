#pragma once

#include "Wifi.h"

typedef struct {
    wifi_profile_info_t info;
    char password[WIFI_PASSWORD_LIMIT + 1];
    uint8_t hidden_bssid[6];
} wifi_profile_t;

// Mutations and load run on the Wi-Fi storage task. Readers only access the published RAM copy.
esp_err_t wifi_profiles_load(void);
esp_err_t wifi_profiles_save(const wifi_profile_t *profile, uint32_t *id, bool *updated);
esp_err_t wifi_profiles_note_success(uint32_t id);
esp_err_t wifi_profiles_forget(uint32_t id);
esp_err_t wifi_profiles_set_auto(bool enabled);

bool wifi_profiles_get(uint32_t id, wifi_profile_t *profile);
uint32_t wifi_profiles_find(const char *ssid, wifi_security_t security, const uint8_t *bssid);
size_t wifi_profiles_list(wifi_profile_info_t *results, bool *automatic, uint32_t *last);
bool wifi_profile_valid_password(const char *password, wifi_security_t security);
