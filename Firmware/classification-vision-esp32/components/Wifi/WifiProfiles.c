#include "WifiProfiles.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "nvs.h"

enum { FORMAT_VERSION = 1, HEADER_BYTES = 11, RECORD_BYTES = 14 + WIFI_SSID_LIMIT + WIFI_PASSWORD_LIMIT };
static const char *const profile_namespace = "wifi_profiles";
static const char *const profile_key = "profiles";
static const uint8_t no_bssid[6];

typedef struct {
    wifi_profile_t profiles[WIFI_PROFILE_LIMIT];
    uint32_t next_id, last;
    uint8_t count;
    bool automatic;
} collection_t;

static portMUX_TYPE collection_lock = portMUX_INITIALIZER_UNLOCKED;
static collection_t current = { .automatic = true, .next_id = 1 };
static collection_t staged; // Exclusive to the storage task.

static uint32_t read_id(const uint8_t *bytes)
{
    return bytes[0] | ((uint32_t)bytes[1] << 8) | ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
}

static void write_id(uint8_t *bytes, uint32_t id)
{
    for (unsigned i = 0; i < 4; i++) bytes[i] = id >> (8 * i);
}

static wifi_profile_t *find_id(collection_t *collection, uint32_t id)
{
    for (unsigned i = 0; i < collection->count; i++) {
        if (collection->profiles[i].info.id == id) return &collection->profiles[i];
    }
    return NULL;
}

bool wifi_profile_valid_password(const char *password, wifi_security_t security)
{
    if (!wifi_security_supported(security) || !password) return false;
    size_t length = strnlen(password, WIFI_PASSWORD_LIMIT + 1);
    if (!wifi_security_needs_password(security)) return length == 0;
    if (security == WIFI_SECURITY_WEP && (length == 10 || length == 26))
        return strspn(password, "0123456789abcdefABCDEF") == length;
    if (length == WIFI_PASSWORD_LIMIT) {
        const bool psk = security == WIFI_SECURITY_WPA || security == WIFI_SECURITY_WPA2 ||
                         security == WIFI_SECURITY_WPA_WPA2;
        return psk && strspn(password, "0123456789abcdefABCDEF") == length;
    }
    if (security == WIFI_SECURITY_WEP ? length != 5 && length != 13 : length < 8 || length >= WIFI_PASSWORD_LIMIT)
        return false;
    for (size_t i = 0; i < length; i++) {
        if ((unsigned char)password[i] < 32 || (unsigned char)password[i] > 126) return false;
    }
    return true;
}

static bool same_network(const wifi_profile_t *profile, const char *ssid, wifi_security_t security)
{
    return profile->info.security == security && strncmp(profile->info.ssid, ssid, WIFI_SSID_LIMIT) == 0;
}

static bool decode(const uint8_t *blob, size_t size)
{
    if (size < HEADER_BYTES || blob[0] != FORMAT_VERSION || blob[1] > WIFI_PROFILE_LIMIT || blob[2] > 1 ||
        size != HEADER_BYTES + blob[1] * (size_t)RECORD_BYTES) return false;
    staged.automatic = blob[2];
    staged.last = read_id(blob + 3);
    staged.next_id = read_id(blob + 7);
    if (!staged.next_id) return false;
    for (unsigned i = 0; i < blob[1]; i++) {
        const uint8_t *record = blob + HEADER_BYTES + i * RECORD_BYTES;
        uint32_t id = read_id(record);
        size_t ssid = record[12], password = record[13];
        if (!id || id >= staged.next_id || find_id(&staged, id) || record[5] > 1 ||
            !ssid || ssid > WIFI_SSID_LIMIT || password > WIFI_PASSWORD_LIMIT ||
            memchr(record + 14, 0, ssid) || memchr(record + 14 + WIFI_SSID_LIMIT, 0, password)) return false;
        wifi_profile_t *profile = &staged.profiles[i];
        profile->info.id = id;
        profile->info.security = record[4];
        memcpy(profile->info.ssid, record + 14, ssid);
        memcpy(profile->password, record + 14 + WIFI_SSID_LIMIT, password);
        if (record[5]) {
            memcpy(profile->hidden_bssid, record + 6, sizeof(no_bssid));
            if (!memcmp(profile->hidden_bssid, no_bssid, sizeof(no_bssid)) || profile->hidden_bssid[0] & 1) return false;
        }
        if (!wifi_profile_valid_password(profile->password, profile->info.security)) return false;
        for (unsigned j = 0; j < i; j++) {
            if (same_network(&staged.profiles[j], profile->info.ssid, profile->info.security)) return false;
        }
        staged.count++;
    }
    return !staged.last || find_id(&staged, staged.last);
}

static void publish(void)
{
    portENTER_CRITICAL(&collection_lock);
    current = staged;
    portEXIT_CRITICAL(&collection_lock);
}

esp_err_t wifi_profiles_load(void)
{
    uint8_t blob[HEADER_BYTES + WIFI_PROFILE_LIMIT * RECORD_BYTES];
    size_t size = sizeof(blob);
    nvs_handle_t handle;
    esp_err_t err = nvs_open(profile_namespace, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        err = nvs_get_blob(handle, profile_key, blob, &size);
        nvs_close(handle);
        if (err == ESP_OK) {
            if (decode(blob, size)) publish();
            else err = ESP_ERR_INVALID_RESPONSE;
        }
    }
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        staged = (collection_t){ .next_id = 1, .automatic = true };
        publish();
        err = ESP_OK;
    }
    explicit_bzero(blob, sizeof(blob));
    explicit_bzero(&staged, sizeof(staged));
    return err;
}

static esp_err_t commit(void)
{
    uint8_t blob[HEADER_BYTES + WIFI_PROFILE_LIMIT * RECORD_BYTES] = {FORMAT_VERSION, staged.count, staged.automatic};
    write_id(blob + 3, staged.last);
    write_id(blob + 7, staged.next_id);
    for (unsigned i = 0; i < staged.count; i++) {
        const wifi_profile_t *profile = &staged.profiles[i];
        uint8_t *record = blob + HEADER_BYTES + i * RECORD_BYTES;
        write_id(record, profile->info.id);
        record[4] = profile->info.security;
        record[5] = memcmp(profile->hidden_bssid, no_bssid, sizeof(no_bssid)) != 0;
        memcpy(record + 6, profile->hidden_bssid, sizeof(no_bssid));
        record[12] = strlen(profile->info.ssid);
        record[13] = strlen(profile->password);
        memcpy(record + 14, profile->info.ssid, record[12]);
        memcpy(record + 14 + WIFI_SSID_LIMIT, profile->password, record[13]);
    }
    nvs_handle_t handle;
    esp_err_t err = nvs_open(profile_namespace, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_set_blob(handle, profile_key, blob, HEADER_BYTES + staged.count * RECORD_BYTES);
        if (err == ESP_OK) err = nvs_commit(handle);
        nvs_close(handle);
    }
    if (err == ESP_OK) publish();
    explicit_bzero(blob, sizeof(blob));
    explicit_bzero(&staged, sizeof(staged));
    return err;
}

esp_err_t wifi_profiles_save(const wifi_profile_t *profile, uint32_t *id, bool *updated)
{
    staged = current;
    wifi_profile_t *slot = NULL;
    for (unsigned i = 0; i < staged.count; i++) {
        if (same_network(&staged.profiles[i], profile->info.ssid, profile->info.security)) {
            slot = &staged.profiles[i];
            break;
        }
    }
    // An explicit save can refresh the hint for an AP that no longer broadcasts its name.
    bool hidden_hint_changed = slot && memcmp(profile->hidden_bssid, no_bssid, sizeof(no_bssid)) &&
                               memcmp(slot->hidden_bssid, profile->hidden_bssid, sizeof(no_bssid));
    *updated = slot && (strcmp(slot->password, profile->password) || hidden_hint_changed);
    if (slot && !*updated) {
        uint32_t known = slot->info.id;
        explicit_bzero(&staged, sizeof(staged));
        *id = known;
        return wifi_profiles_note_success(known);
    }
    if (!slot && (staged.count == WIFI_PROFILE_LIMIT || staged.next_id == UINT32_MAX)) {
        explicit_bzero(&staged, sizeof(staged));
        return ESP_ERR_NO_MEM;
    }
    *id = slot ? slot->info.id : staged.next_id++;
    if (!slot) slot = &staged.profiles[staged.count++];
    *slot = *profile;
    slot->info.id = *id;
    staged.last = *id;
    return commit();
}

esp_err_t wifi_profiles_note_success(uint32_t id)
{
    if (!find_id(&current, id)) return ESP_ERR_NOT_FOUND;
    if (current.last == id) return ESP_OK;
    staged = current;
    staged.last = id;
    return commit();
}

esp_err_t wifi_profiles_forget(uint32_t id)
{
    if (!find_id(&current, id)) return ESP_ERR_NOT_FOUND;
    staged = current;
    wifi_profile_t *slot = find_id(&staged, id);
    size_t index = slot - staged.profiles;
    memmove(slot, slot + 1, (--staged.count - index) * sizeof(*slot));
    explicit_bzero(&staged.profiles[staged.count], sizeof(*slot));
    if (staged.last == id) staged.last = 0;
    return commit();
}

esp_err_t wifi_profiles_set_auto(bool enabled)
{
    if (current.automatic == enabled) return ESP_OK;
    staged = current;
    staged.automatic = enabled;
    return commit();
}

bool wifi_profiles_get(uint32_t id, wifi_profile_t *profile)
{
    portENTER_CRITICAL(&collection_lock);
    const wifi_profile_t *slot = find_id(&current, id);
    if (slot && profile) *profile = *slot;
    portEXIT_CRITICAL(&collection_lock);
    return slot != NULL;
}

uint32_t wifi_profiles_find(const char *ssid, wifi_security_t security, const uint8_t *bssid)
{
    uint32_t id = 0;
    portENTER_CRITICAL(&collection_lock);
    for (unsigned i = 0; i < current.count; i++) {
        const wifi_profile_t *profile = &current.profiles[i];
        bool hidden = !ssid[0] && bssid && memcmp(bssid, no_bssid, sizeof(no_bssid)) &&
                      !memcmp(profile->hidden_bssid, bssid, sizeof(no_bssid));
        if (same_network(profile, ssid, security) || (hidden && profile->info.security == security)) {
            id = profile->info.id;
            break;
        }
    }
    portEXIT_CRITICAL(&collection_lock);
    return id;
}

size_t wifi_profiles_list(wifi_profile_info_t *results, bool *automatic, uint32_t *last)
{
    portENTER_CRITICAL(&collection_lock);
    size_t count = current.count;
    if (automatic) *automatic = current.automatic;
    if (last) *last = current.last;
    if (results) {
        for (size_t i = 0; i < count; i++) results[i] = current.profiles[i].info;
    }
    portEXIT_CRITICAL(&collection_lock);
    return count;
}
