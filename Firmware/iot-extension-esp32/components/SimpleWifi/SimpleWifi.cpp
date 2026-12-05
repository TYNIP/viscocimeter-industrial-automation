#include "SimpleWifi.h"

#include <atomic>
#include <cstring>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

namespace
{
constexpr char TAG[] = "SimpleWifi";
constexpr unsigned MAX_RETRIES = 3;
constexpr int64_t RETRY_INTERVAL_US = 2000000;

enum class State { Idle, Connecting, Associated, HasIp, RetryPending };
std::atomic<State> state{State::Idle};
esp_netif_t* station = nullptr;
bool ready = false;
unsigned retries = 0;
int64_t retryAt = 0;

bool ok(esp_err_t result, const char* operation)
{
    if (result == ESP_OK) return true;
    ESP_LOGW(TAG, "%s: %s", operation, esp_err_to_name(result));
    return false;
}

void onEvent(void*, esp_event_base_t base, int32_t id, void* data)
{
    State current = state.load();
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED && current == State::Connecting)
        state.store(State::Associated);
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED &&
        (current == State::Connecting || current == State::Associated || current == State::HasIp))
        state.store(State::RetryPending);
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP && current == State::Associated &&
        data && static_cast<ip_event_got_ip_t*>(data)->esp_netif == station)
        state.store(State::HasIp);
    if (base == IP_EVENT && id == IP_EVENT_STA_LOST_IP && current == State::HasIp)
        state.store(State::Associated);
}
}

bool SimpleWifi::setup()
{
    if (ready) return true;

    wifi_mode_t mode;
    if (esp_wifi_get_mode(&mode) != ESP_ERR_WIFI_NOT_INIT)
    {
        ESP_LOGW(TAG, "Wi-Fi driver already has an owner");
        return false;
    }
    if (!ok(nvs_flash_init(), "NVS initialization") || !ok(esp_netif_init(), "Network initialization"))
        return false;
    esp_err_t result = esp_event_loop_create_default();
    if (result != ESP_ERR_INVALID_STATE && !ok(result, "Default event loop")) return false;

    const wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    if (!ok(esp_wifi_init(&config), "Wi-Fi initialization")) return false;

    esp_event_handler_instance_t wifiHandler = nullptr, ipHandler = nullptr;
    station = esp_netif_create_default_wifi_sta();
    ready = station &&
            ok(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, onEvent, nullptr, &wifiHandler), "Wi-Fi events") &&
            ok(esp_event_handler_instance_register(IP_EVENT, ESP_EVENT_ANY_ID, onEvent, nullptr, &ipHandler), "IP events") &&
            ok(esp_wifi_set_storage(WIFI_STORAGE_RAM), "Wi-Fi RAM storage") &&
            ok(esp_wifi_set_mode(WIFI_MODE_STA), "Wi-Fi station mode") &&
            ok(esp_wifi_start(), "Wi-Fi start");

    if (!ready)
    {
        if (ipHandler) esp_event_handler_instance_unregister(IP_EVENT, ESP_EVENT_ANY_ID, ipHandler);
        if (wifiHandler) esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, wifiHandler);
        if (station) esp_netif_destroy_default_wifi(station);
        station = nullptr;
        ok(esp_wifi_deinit(), "Wi-Fi cleanup");
    }
    return ready;
}

bool SimpleWifi::connect(const char* ssid, const char* password)
{
    if (!ready || state.load() != State::Idle || !ssid || !password) return false;

    wifi_config_t config{};
    const size_t ssidSize = strnlen(ssid, sizeof(config.sta.ssid) + 1);
    const size_t passwordSize = strnlen(password, sizeof(config.sta.password) + 1);
    if (!ssidSize || ssidSize > sizeof(config.sta.ssid) || passwordSize > sizeof(config.sta.password))
        return false;
    std::memcpy(config.sta.ssid, ssid, ssidSize);
    std::memcpy(config.sta.password, password, passwordSize);
    if (!ok(esp_wifi_set_config(WIFI_IF_STA, &config), "Wi-Fi station configuration")) return false;

    retries = 0;
    retryAt = 0;
    state.store(State::Connecting);
    if (ok(esp_wifi_connect(), "Wi-Fi connection request")) return true;
    state.store(State::Idle);
    return false;
}

void SimpleWifi::update()
{
    const State current = state.load();
    if (current == State::HasIp) retries = 0;
    if (current != State::RetryPending) return;
    if (retries == MAX_RETRIES)
    {
        ESP_LOGW(TAG, "Wi-Fi retry limit reached");
        state.store(State::Idle);
        retryAt = 0;
        return;
    }

    const int64_t now = esp_timer_get_time();
    if (!retryAt) retryAt = now + RETRY_INTERVAL_US;
    if (now < retryAt) return;

    retryAt = 0;
    ++retries;
    state.store(State::Connecting);
    if (!ok(esp_wifi_connect(), "Wi-Fi retry request")) state.store(State::RetryPending);
}

bool SimpleWifi::associated()
{
    const State current = state.load();
    return current == State::Associated || current == State::HasIp;
}

bool SimpleWifi::hasIp() { return state.load() == State::HasIp; }

uint8_t SimpleWifi::channel()
{
    uint8_t primary = 0;
    wifi_second_chan_t secondary;
    if (ready && esp_wifi_get_channel(&primary, &secondary) == ESP_OK) return primary;
    return 0;
}
