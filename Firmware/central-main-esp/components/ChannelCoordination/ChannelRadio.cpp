#include "ChannelRadio.h"

#include <cstring>
#include "SimpleESPNow.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"

#ifdef V01_CHANNEL_KEY_PROVISIONED
#include "ChannelLocalKey.h"
#endif

namespace channel {
namespace {
constexpr char tag[] = "ChannelRadio";
constexpr unsigned capacity = 8;
constexpr int64_t sendTimeout = 1000000;
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
SimpleESPNow transport;
const uint8_t* peer;
const uint8_t* self;
bool ready, lost, pending, classificationPending;
bool callbackTimedOut, callbackRecovered, macFailed;
int64_t pendingAt;
int64_t nextMacWarning;
enum Traffic { Coordination, Occupancy, TrafficCount };
Traffic pendingTraffic;
bool sendingHeartbeat{}, failedHeartbeat{};
struct Delivery { unsigned completed{}, failed{}; };
Delivery delivery[TrafficCount];
Packet queue[capacity], latest;
unsigned head, count;

constexpr unsigned extensionCapacity = 4;
constexpr int64_t extensionDrainUs = 100000;
uint8_t extensionPeer[6];
bool extensionReady, extensionPending, extensionLost;
int64_t extensionPendingAt;
enum class ExtensionMac { Waiting, Ack, Fail, Missing };
ExtensionMac extensionMac{}, extensionReported{};
esp_err_t extensionSendError{};
ExtensionPacket extensionQueue[extensionCapacity];
unsigned extensionHead, extensionCount;

bool cameraSlotAvailable(int64_t now)
{
    return !pending && (!extensionPending || now - extensionPendingAt >= extensionDrainUs);
}

[[maybe_unused]] void receive(const esp_now_recv_info_t* info, const uint8_t* bytes, int size)
{
    if (!info || !info->src_addr || !info->des_addr || !bytes ||
        std::memcmp(info->des_addr, self, 6)) return;

    const auto received = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    if (extensionReady && !std::memcmp(info->src_addr, extensionPeer, 6)) {
        if (size >= 5 && size <= int(sizeof(ExtensionPacket::data)) && !std::memcmp(bytes, "TYPE:", 5)) {
            if (extensionCount == extensionCapacity) {
                extensionLost = true;
            } else {
                auto& packet = extensionQueue[(extensionHead + extensionCount++) % extensionCapacity];
                packet.received = received;
                packet.size = uint8_t(size);
                std::memcpy(packet.data, bytes, size_t(size));
            }
        }
        portEXIT_CRITICAL(&lock);
        return;
    }
    if (std::memcmp(info->src_addr, peer, 6)) {
        portEXIT_CRITICAL(&lock);
        return;
    }
    const bool isControl = size == wireSize && bytes[0] == 0x56 && bytes[1] == 0x43 && bytes[2] == 2;
    const bool isClassification = self == centralMac && size == 3 &&
                                  bytes[0] <= 3 && bytes[1] <= 3 && bytes[2] <= 3;
    if (!isControl && !isClassification) {
        portEXIT_CRITICAL(&lock);
        return;
    }
    if (isControl && count == capacity) {
        lost = true;
    } else {
        Packet& packet = isControl ? queue[(head + count) % capacity] : latest;
        packet.received = received;
        packet.size = uint8_t(size);
        std::memcpy(packet.source, info->src_addr, 6);
        std::memcpy(packet.data, bytes, size_t(size));
        if (isControl) ++count;
        else classificationPending = true;
    }
    portEXIT_CRITICAL(&lock);
}
}

uint8_t savedChannel(uint8_t fallback)
{
    nvs_handle_t handle;
    uint8_t saved = 0;
    const auto opened = nvs_open("channel", NVS_READONLY, &handle);
    if (opened == ESP_OK) {
        const auto result = nvs_get_u8(handle, "verified", &saved);
        nvs_close(handle);
        if (result != ESP_OK && result != ESP_ERR_NVS_NOT_FOUND)
            ESP_LOGW(tag, "Could not read saved channel");
    } else if (opened != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(tag, "Could not open saved channel");
    }
    return allowed(saved, UINT16_MAX) ? saved : fallback;
}

bool saveChannel(uint8_t current)
{
    if (!allowed(current, UINT16_MAX)) return false;
    if (savedChannel(0) == current) return true;
    nvs_handle_t handle;
    if (nvs_open("channel", NVS_READWRITE, &handle) != ESP_OK) return false;
    auto result = nvs_set_u8(handle, "verified", current);
    if (result == ESP_OK) result = nvs_commit(handle);
    nvs_close(handle);
    if (result != ESP_OK) ESP_LOGW(tag, "Could not save verified channel");
    return result == ESP_OK;
}

namespace {
[[maybe_unused]] void sent(const esp_now_send_info_t* info, esp_now_send_status_t status)
{
    if (!info || !info->des_addr) return;
    portENTER_CRITICAL(&lock);
    if (pending && !std::memcmp(info->des_addr, peer, 6)) {
        ++delivery[pendingTraffic].completed;
        if (status != ESP_NOW_SEND_SUCCESS && sendingHeartbeat) failedHeartbeat=true;
        if (status!=ESP_NOW_SEND_SUCCESS) { ++delivery[pendingTraffic].failed; macFailed=true; }
        callbackRecovered |= callbackTimedOut;
        pending = callbackTimedOut = false;
    } else if (extensionReady && extensionPending && !std::memcmp(info->des_addr, extensionPeer, 6)) {
        extensionPending = false;
        extensionMac = status == ESP_NOW_SEND_SUCCESS ? ExtensionMac::Ack : ExtensionMac::Fail;
    }
    portEXIT_CRITICAL(&lock);
}
}

bool Radio::start(Role role, uint8_t channel)
{
#ifndef V01_CHANNEL_KEY_PROVISIONED
    (void)role;
    (void)channel;
    ESP_LOGE(tag, "Pair keys missing; ESP-NOW disabled");
    return false;
#else
    if (ready) return false;
    peer = role == Role::central ? cameraMac : centralMac;
    self = role == Role::central ? centralMac : cameraMac;
    uint8_t mac[6];
    if (!transport.setup(channel, false)) return false;
    if (transport.getStaMac(mac) && !std::memcmp(mac, self, sizeof(mac))) {
        esp_now_peer_info_t keyedPeer{};
        std::memcpy(keyedPeer.peer_addr, peer, 6);
        std::memcpy(keyedPeer.lmk, channel_keys + ESP_NOW_KEY_LEN, ESP_NOW_KEY_LEN);
        keyedPeer.ifidx = WIFI_IF_STA;
        keyedPeer.channel = 0;
        keyedPeer.encrypt = true;
        if (esp_now_set_pmk(channel_keys) == ESP_OK && esp_now_add_peer(&keyedPeer) == ESP_OK &&
            esp_now_register_recv_cb(receive) == ESP_OK && esp_now_register_send_cb(sent) == ESP_OK) {
            ready = true;
            wifi_ps_type_t ps;
            int8_t power;
            if (esp_wifi_get_ps(&ps)==ESP_OK && esp_wifi_get_max_tx_power(&power)==ESP_OK)
                ESP_LOGI(tag, "STA power save=%d TX ceiling=%d quarter-dBm", int(ps), int(power));
            ESP_LOGI(tag, "Encrypted Station peer on channel %u", unsigned(current()));
            return true;
        }
    }
    esp_now_deinit();
    ESP_LOGE(tag, "Encrypted peer initialization failed; check Station MAC and Wi-Fi");
    return false;
#endif
}

bool Radio::send(const uint8_t* data, size_t size, int64_t now)
{
    if (!ready || !data || (size != wireSize && (self != cameraMac || size != 3))) return false;
    portENTER_CRITICAL(&lock);
    const bool available = cameraSlotAvailable(now);
    if (available) {
        pendingTraffic = size==wireSize ? Coordination : Occupancy;
        sendingHeartbeat = size==wireSize && data[3]==uint8_t(Type::status);
        pending = true;
        pendingAt = now;
    }
    portEXIT_CRITICAL(&lock);
    if (!available) return false;
    if (transport.send(peer, data, size)) return true;
    portENTER_CRITICAL(&lock);
    if (sendingHeartbeat) failedHeartbeat=true;
    pending = false;
    portEXIT_CRITICAL(&lock);
    return false;
}

void Radio::service(int64_t now)
{
    portENTER_CRITICAL(&lock);
    const bool timedOut = pending && !callbackTimedOut && now - pendingAt >= sendTimeout;
    const bool recovered = callbackRecovered;
    callbackRecovered = false;
    const bool warnMacFailure = macFailed && now >= nextMacWarning;
    Delivery totals[TrafficCount]{};
    if (warnMacFailure) {
        std::memcpy(totals,delivery,sizeof(totals));
        nextMacWarning = now + 5000000;
        macFailed = false;
    }
    if (timedOut) {
        callbackTimedOut = true;
        lost = true;
    }
    if (extensionPending && now - extensionPendingAt >= sendTimeout)
        extensionMac = ExtensionMac::Missing;
    const auto extensionStatus = extensionMac;
    portEXIT_CRITICAL(&lock);
    if (extensionStatus != extensionReported) {
        extensionReported = extensionStatus;
        if (extensionStatus == ExtensionMac::Ack) ESP_LOGI("IoT Extension", "ESP-NOW MAC ACK");
        if (extensionStatus == ExtensionMac::Fail) ESP_LOGW("IoT Extension", "ESP-NOW MAC ACK missing");
        if (extensionStatus == ExtensionMac::Missing) ESP_LOGW("IoT Extension", "ESP-NOW send callback timed out");
    }
    // Suspend sends until the callback attributable to the outstanding packet arrives.
    if (timedOut) ESP_LOGW(tag, "Send callback missing; transmission suspended");
    if (recovered) ESP_LOGI(tag, "Outstanding send callback arrived; transmission resumed");
    if (warnMacFailure) ESP_LOGW(tag, "Peer ch=%u MAC failures/completions: coordination=%u/%u occupancy=%u/%u",
        unsigned(current()), totals[Coordination].failed, totals[Coordination].completed,
        totals[Occupancy].failed, totals[Occupancy].completed);
}

bool Radio::overflowed()
{
    portENTER_CRITICAL(&lock);
    const bool result = lost;
    if (lost) head = count = 0;
    lost = false;
    portEXIT_CRITICAL(&lock);
    return result;
}

bool Radio::control(Packet& frame)
{
    portENTER_CRITICAL(&lock);
    const bool available = count != 0 && !lost;
    if (available) {
        frame = queue[head];
        head = (head + 1) % capacity;
        --count;
    }
    portEXIT_CRITICAL(&lock);
    return available;
}

bool Radio::classification(Packet& frame)
{
    portENTER_CRITICAL(&lock);
    const bool available = classificationPending;
    if (available) frame = latest;
    classificationPending = false;
    portEXIT_CRITICAL(&lock);
    return available;
}

uint8_t Radio::current() const
{
    return ready ? transport.channel() : 0;
}

bool Radio::transmitIdle() const
{
    const auto now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    const bool idle = cameraSlotAvailable(now);
    portEXIT_CRITICAL(&lock);
    return idle;
}

bool Radio::takeFailedHeartbeat()
{
    portENTER_CRITICAL(&lock);
    const bool failed=failedHeartbeat;
    failedHeartbeat=false;
    portEXIT_CRITICAL(&lock);
    return failed;
}

bool Radio::changeCentralChannel(uint8_t channel)
{
    if (!ready || self != centralMac || !allowed(channel, allowedChannels())) return false;
    wifi_ap_record_t ap{};
    if (esp_wifi_sta_get_ap_info(&ap) != ESP_ERR_WIFI_NOT_CONNECT) return false;
    return esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE) == ESP_OK && current() == channel;
}

uint16_t Radio::allowedChannels() const
{
    wifi_country_t country{};
    if (!ready || esp_wifi_get_country(&country) != ESP_OK) return 0;
    uint16_t mask = 0;
    for (unsigned ch = country.schan; ch < country.schan + country.nchan && ch <= 14; ++ch)
        mask |= 1u << ch;
    return mask;
}
bool Radio::addExtensionPeer(const uint8_t (&mac)[6], const uint8_t* lmk)
{
#ifndef V01_IOT_KEY_PROVISIONED
    (void)mac;
    (void)lmk;
    return false;
#else
    constexpr uint8_t zero[6]{};
    if (!ready || self != centralMac || extensionReady || !lmk || (mac[0] & 1) ||
        !std::memcmp(mac, zero, 6) || !std::memcmp(mac, peer, 6) || !std::memcmp(mac, self, 6)) return false;
    esp_now_peer_info_t keyedPeer{};
    std::memcpy(keyedPeer.peer_addr, mac, 6);
    std::memcpy(keyedPeer.lmk, lmk, ESP_NOW_KEY_LEN);
    keyedPeer.ifidx = WIFI_IF_STA;
    keyedPeer.channel = 0;
    keyedPeer.encrypt = true;
    const auto result = esp_now_add_peer(&keyedPeer);
    if (result != ESP_OK) {
        ESP_LOGW("IoT Extension", "esp_now_add_peer: %s", esp_err_to_name(result));
        return false;
    }

    portENTER_CRITICAL(&lock);
    std::memcpy(extensionPeer, mac, 6);
    extensionReady = true;
    portEXIT_CRITICAL(&lock);
    return true;
#endif
}

bool Radio::sendExtension(const char* data, size_t size, int64_t now)
{
    if (!extensionReady || !data || !size || size > sizeof(ExtensionPacket::data)) return false;
    portENTER_CRITICAL(&lock);
    const bool available = !pending && !extensionPending;
    if (available) {
        extensionPending = true;
        extensionPendingAt = now;
    }
    portEXIT_CRITICAL(&lock);
    if (!available) return false;
    const auto result = esp_now_send(extensionPeer, reinterpret_cast<const uint8_t*>(data), size);
    if (result == ESP_OK) return true;
    if (result != extensionSendError) {
        extensionSendError = result;
        ESP_LOGW("IoT Extension", "esp_now_send: %s", esp_err_to_name(result));
    }
    portENTER_CRITICAL(&lock);
    extensionPending = false;
    portEXIT_CRITICAL(&lock);
    return false;
}

bool Radio::readExtension(ExtensionPacket& packet)
{
    portENTER_CRITICAL(&lock);
    const bool available = extensionCount && !extensionLost;
    if (available) {
        packet = extensionQueue[extensionHead];
        extensionHead = (extensionHead + 1) % extensionCapacity;
        --extensionCount;
    }
    portEXIT_CRITICAL(&lock);
    return available;
}

bool Radio::extensionOverflowed()
{
    portENTER_CRITICAL(&lock);
    const bool overflowed = extensionLost;
    portEXIT_CRITICAL(&lock);
    return overflowed;
}

void Radio::flushExtension()
{
    portENTER_CRITICAL(&lock);
    extensionHead = extensionCount = 0;
    extensionLost = false;
    portEXIT_CRITICAL(&lock);
}

}
