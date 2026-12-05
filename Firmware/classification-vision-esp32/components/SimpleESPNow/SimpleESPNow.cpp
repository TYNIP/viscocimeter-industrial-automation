#include "SimpleESPNow.h"

#include <cstring>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "nvs_flash.h"

namespace {
constexpr char TAG[] = "SimpleESPNow";
constexpr size_t MAX_PACKET = 250;
constexpr uint8_t MAX_CHANNEL = 14;
bool ready = false;
uint8_t staMac[ESP_NOW_ETH_ALEN];
portMUX_TYPE rxLock = portMUX_INITIALIZER_UNLOCKED;
uint8_t rxData[MAX_PACKET];
uint8_t rxSource[ESP_NOW_ETH_ALEN];
size_t rxSize = 0;

bool ok(esp_err_t result, const char* operation)
{
    if (result == ESP_OK) return true;
    ESP_LOGE(TAG, "%s: %s", operation, esp_err_to_name(result));
    return false;
}

bool validMac(const uint8_t* mac)
{
    constexpr uint8_t zero[ESP_NOW_ETH_ALEN] = {};
    return mac && !(mac[0] & 1) && std::memcmp(mac, zero, sizeof(zero)) != 0;
}

bool validSize(size_t size) { return size > 0 && size <= MAX_PACKET; }

uint8_t wifiChannel()
{
    uint8_t primary = 0;
    wifi_second_chan_t secondary;
    return ok(esp_wifi_get_channel(&primary, &secondary), "Wi-Fi channel query") ? primary : 0;
}

bool matchesChannel(uint8_t requested, uint8_t actual)
{
    if (actual && (!requested || requested == actual)) return true;
    ESP_LOGE(TAG, "Wi-Fi channel conflict: requested %u, current %u",
             unsigned(requested), unsigned(actual));
    return false;
}

bool prepareWifi(uint8_t requested)
{
    wifi_mode_t mode = WIFI_MODE_NULL;
    esp_err_t result = esp_wifi_get_mode(&mode);
    if (result == ESP_ERR_WIFI_NOT_INIT) {
        // ESP-IDF conserva NVS y esp_netif si otra librería ya los inicializó.
        if (!ok(nvs_flash_init(), "NVS initialization") ||
            !ok(esp_netif_init(), "Network initialization")) return false;
        result = esp_event_loop_create_default();
        if (result != ESP_ERR_INVALID_STATE && !ok(result, "Default event loop")) return false;
        wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
        if (!ok(esp_wifi_init(&config), "Wi-Fi initialization")) return false;
    } else if (!ok(result, "Wi-Fi mode query")) {
        return false;
    }

    if (mode == WIFI_MODE_NULL) {
        if (!ok(esp_wifi_set_mode(WIFI_MODE_STA), "Wi-Fi station mode")) return false;
        mode = WIFI_MODE_STA;
    }
    if (mode != WIFI_MODE_STA && mode != WIFI_MODE_APSTA) {
        ESP_LOGE(TAG, "Wi-Fi mode %d has no station interface", int(mode));
        return false;
    }

    wifi_ap_record_t ap{};
    result = esp_wifi_sta_get_ap_info(&ap);
    if (result == ESP_OK) return matchesChannel(requested, ap.primary);
    if (result == ESP_ERR_WIFI_NOT_CONNECT) return matchesChannel(requested, wifiChannel());
    // Sin bloque de control STA, el driver está inicializado pero no iniciado.
    if (result != ESP_ERR_WIFI_CONN && result != ESP_ERR_WIFI_NOT_STARTED)
        return ok(result, "Wi-Fi station status");
    if (!ok(esp_wifi_start(), "Wi-Fi start")) return false;
    if (requested && !ok(esp_wifi_set_channel(requested, WIFI_SECOND_CHAN_NONE), "Wi-Fi channel setup")) {
        ok(esp_wifi_stop(), "Wi-Fi stop after channel setup failure");
        return false;
    }
    return matchesChannel(requested, wifiChannel());
}

void onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int size)
{
    if (!info || !validMac(info->src_addr) || !info->des_addr || !data ||
        size <= 0 || !validSize(size_t(size)) ||
        std::memcmp(info->des_addr, staMac, sizeof(staMac)) != 0) return;

    portENTER_CRITICAL(&rxLock);
    std::memcpy(rxData, data, size_t(size));
    std::memcpy(rxSource, info->src_addr, sizeof(rxSource));
    rxSize = size_t(size);
    portEXIT_CRITICAL(&rxLock);
}
}

bool SimpleESPNow::setup(uint8_t requested)
{
    return setup(requested, true);
}

bool SimpleESPNow::setup(uint8_t requested, bool installReceiver)
{
    if (requested > MAX_CHANNEL) {
        ESP_LOGE(TAG, "Invalid Wi-Fi channel %u", unsigned(requested));
        return false;
    }
    if (ready) return matchesChannel(requested, wifiChannel());
    if (!prepareWifi(requested) ||
        !ok(esp_wifi_get_mac(WIFI_IF_STA, staMac), "Wi-Fi station MAC")) return false;

    esp_now_peer_num_t peers{};
    esp_err_t result = esp_now_get_peer_num(&peers);
    if (result == ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW is already managed by another component");
        return false;
    }
    if (result != ESP_ERR_ESPNOW_NOT_INIT) return ok(result, "ESP-NOW status");
    if (!ok(esp_now_init(), "ESP-NOW initialization")) return false;
    if (installReceiver && !ok(esp_now_register_recv_cb(onReceive), "ESP-NOW receive callback")) {
        ok(esp_now_deinit(), "ESP-NOW cleanup");
        return false;
    }

    ready = true;
    ESP_LOGI(TAG, "Initialized");
    ESP_LOGI(TAG, "STA MAC: " MACSTR, MAC2STR(staMac));
    ESP_LOGI(TAG, "Channel: %u", unsigned(channel()));
    return true;
}

bool SimpleESPNow::addPeer(const uint8_t* mac)
{
    if (!ready || !validMac(mac)) return false;
    esp_now_peer_info_t peer{};
    std::memcpy(peer.peer_addr, mac, sizeof(peer.peer_addr));
    peer.ifidx = WIFI_IF_STA;
    peer.channel = 0; // Sigue el canal actual de STA, incluso si cambia el canal del AP.
    esp_err_t result = esp_now_add_peer(&peer);
    return result == ESP_ERR_ESPNOW_EXIST || ok(result, "ESP-NOW add peer");
}

bool SimpleESPNow::send(const uint8_t* mac, const void* data, size_t size)
{
    return ready && validMac(mac) && data && validSize(size) &&
           esp_now_send(mac, static_cast<const uint8_t*>(data), size) == ESP_OK;
}

bool SimpleESPNow::receive(void* data, size_t size, uint8_t* sourceMac)
{
    if (!ready || !data || !validSize(size)) return false;

    portENTER_CRITICAL(&rxLock);
    bool matches = rxSize == size;
    if (matches) {
        std::memcpy(data, rxData, size);
        if (sourceMac) std::memcpy(sourceMac, rxSource, sizeof(rxSource));
    }
    rxSize = 0;
    portEXIT_CRITICAL(&rxLock);
    return matches;
}

bool SimpleESPNow::getStaMac(uint8_t* mac) const
{
    if (!ready || !mac) return false;
    std::memcpy(mac, staMac, sizeof(staMac));
    return true;
}

uint8_t SimpleESPNow::channel() const { return ready ? wifiChannel() : 0; }
