#include "IoT.h"

#include <cstring>
#include "ExtensionLink.h"
#include "Expansion/Expansion.h"
#include "SimpleESPNow.h"
#include "ChannelProtocolV2.h"
#include "config/settings.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"

#ifdef V01_IOT_KEY_PROVISIONED
#include "ExtensionLocalKey.h"
#endif

namespace {
constexpr char tag[] = "IoT";
constexpr unsigned capacity = 4;
struct Packet {
    int64_t received;
    uint8_t size;
    char data[extension::payloadLimit];
};

uint64_t randomNonce()
{
    uint64_t value;
    esp_fill_random(&value, sizeof(value));
    return value;
}

SimpleESPNow radio;
extension::ResultCode apply(const char* name);
extension::ResultCode request(bool left, bool renewal, int64_t expiresAt);
extension::ResultCode automatic(extension::AutoCommand command, uint32_t id, uint32_t maxHoldMs);
void traceStation(const extension::Frame& frame, extension::StationProgress progress)
{
    using extension::StationProgress;
    const auto id = static_cast<unsigned long>(frame.id);
    const auto central = static_cast<unsigned long long>(frame.central);
    const auto extension = static_cast<unsigned long long>(frame.extension);
    if (progress == StationProgress::Expired || progress == StationProgress::Fenced) {
        ESP_LOGW(tag, "NEMA_NEXT %s C=%016llx E=%016llx ID=%lu",
                 progress == StationProgress::Expired ? "expired" : "discarded at safety/session fence",
                 central, extension, id);
        return;
    }
    const char* action = progress == StationProgress::Sent ? "TX queued" :
                         progress == StationProgress::Retried ? "retry queued" : "application receipt ACK";
    ESP_LOGI(tag, "NEMA_NEXT %s C=%016llx E=%016llx ID=%lu", action, central, extension, id);
}
extension::Link link(extension::Role::Extension, randomNonce, apply, request, automatic, traceStation);
uint32_t generation{};
void fenceOutputs()
{
    if (generation == link.generation()) return;
    generation = link.generation();
    Expansion::stop();
    Expansion::snapshot();
}
extension::ResultCode apply(const char* name)
{
    fenceOutputs();
    ESP_LOGI(tag, "%s received", name);
    return Expansion::command(name);
}
extension::ResultCode request(bool left, bool renewal, int64_t expiresAt)
{
    fenceOutputs();
    return Expansion::request(left, renewal, expiresAt);
}
extension::ResultCode automatic(extension::AutoCommand command, uint32_t id, uint32_t maxHoldMs)
{
    fenceOutputs();
    return Expansion::automatic(command, id, maxHoldMs);
}
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Packet packets[capacity];
unsigned head{}, count{};
bool overflow{}, pending{}, ready{}, wasOnline{};
uint8_t self[6]{}, current{};
uint16_t allowed{};
int64_t nextScan{}, pendingAt{};
enum class Mac { Waiting, Ack, Fail, Missing };
Mac macResult{}, macReported{};
esp_err_t sendError{}, tuneError{};
bool scanning{}, helloLogged{}, offerLogged{}, statusLogged{}, malformedLogged{};

[[maybe_unused]] void receive(const esp_now_recv_info_t* info, const uint8_t* data, int size)
{
    if (!info || !data || size <= 0 || size > int(extension::payloadLimit) ||
        !extension::accepts(info->src_addr, info->des_addr, channel::centralMac, self)) return;

    const auto now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    if (count == capacity) {
        overflow = true;
    } else {
        auto& packet = packets[(head + count++) % capacity];
        packet.received = now;
        packet.size = uint8_t(size);
        std::memcpy(packet.data, data, size_t(size));
    }
    portEXIT_CRITICAL(&lock);
}

[[maybe_unused]] void sent(const esp_now_send_info_t* info, esp_now_send_status_t status)
{
    if (!info || !info->des_addr || std::memcmp(info->des_addr, channel::centralMac, 6)) return;
    portENTER_CRITICAL(&lock);
    if (pending) {
        pending = false;
        macResult = status == ESP_NOW_SEND_SUCCESS ? Mac::Ack : Mac::Fail;
    }
    portEXIT_CRITICAL(&lock);
}

bool transmit(const extension::Frame& frame)
{
    char wire[extension::payloadLimit];
    const size_t size = extension::encode(wire, frame);
    if (!size) return false;

    const auto now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    const bool idle = !pending;
    if (idle) {
        pending = true;
        pendingAt = now;
    }
    portEXIT_CRITICAL(&lock);
    if (!idle) return false;

    const auto result = esp_now_send(channel::centralMac, reinterpret_cast<const uint8_t*>(wire), size);
    if (result != ESP_OK) {
        if (result != sendError) {
            sendError = result;
            ESP_LOGW(tag, "esp_now_send: %s", esp_err_to_name(result));
        }
        portENTER_CRITICAL(&lock);
        pending = false;
        portEXIT_CRITICAL(&lock);
        return false;
    }
    if (frame.kind == extension::Kind::Offer && !offerLogged) {
        offerLogged = true;
        ESP_LOGI(tag, "OFFER queued, channel %u", unsigned(current));
    }
    if (frame.kind == extension::Kind::Status && !statusLogged) {
        statusLogged = true;
        ESP_LOGI(tag, "STATUS queued");
    }
    if (frame.kind == extension::Kind::Ack)
        ESP_LOGI(tag, "ACK queued, ID=%lu", static_cast<unsigned long>(frame.id));
    return true;
}

bool read(Packet& packet)
{
    portENTER_CRITICAL(&lock);
    const bool available = count && !overflow;
    if (available) {
        packet = packets[head];
        head = (head + 1) % capacity;
        --count;
    }
    portEXIT_CRITICAL(&lock);
    return available;
}

void followChannel(int64_t now)
{
    if (link.connected()) {
        nextScan = now + IOT_CHANNEL_DWELL_US;
        return;
    }
    if (now < nextScan) return;
    portENTER_CRITICAL(&lock);
    const bool idle = !pending;
    portEXIT_CRITICAL(&lock);
    if (!idle) return;

    nextScan = now + IOT_CHANNEL_DWELL_US;
    const uint8_t next = extension::nextChannel(allowed, current);
    if (!next || current == next) return;
    const auto result = esp_wifi_set_channel(next, WIFI_SECOND_CHAN_NONE);
    if (result != ESP_OK) {
        if (result != tuneError) {
            tuneError = result;
            ESP_LOGW(tag, "esp_wifi_set_channel: %s", esp_err_to_name(result));
        }
        return;
    }
    if (!scanning) {
        scanning = true;
        ESP_LOGI(tag, "Channel recovery started from %u", unsigned(current));
    }
    current = next;
    portENTER_CRITICAL(&lock);
    head = count = 0;
    overflow = false;
    portEXIT_CRITICAL(&lock);
    link.reset(now);
}
}

void IoT::setup()
{
    const auto macError = esp_read_mac(self, ESP_MAC_WIFI_STA);
    if (macError != ESP_OK) {
        ESP_LOGE(tag, "esp_read_mac: %s", esp_err_to_name(macError));
        return;
    }
    ESP_LOGI(tag, "STA MAC: " MACSTR, MAC2STR(self));
#ifndef V01_IOT_KEY_PROVISIONED
    ESP_LOGW(tag, "IoT pair keys missing");
#else
    if (!radio.setup(IOT_START_CHANNEL, false)) return;
    esp_now_peer_info_t central{};
    std::memcpy(central.peer_addr, channel::centralMac, 6);
    std::memcpy(central.lmk, extensionKeys + ESP_NOW_KEY_LEN, ESP_NOW_KEY_LEN);
    central.ifidx = WIFI_IF_STA;
    central.channel = 0;
    central.encrypt = true;

    wifi_country_t country{};
    const char* operation = "esp_wifi_get_country";
    auto result = esp_wifi_get_country(&country);
    if (result == ESP_OK) {
        operation = "esp_now_set_pmk";
        result = esp_now_set_pmk(extensionKeys);
    }
    if (result == ESP_OK) {
        operation = "esp_now_add_peer";
        result = esp_now_add_peer(&central);
    }
    if (result == ESP_OK) {
        operation = "esp_now_register_send_cb";
        result = esp_now_register_send_cb(sent);
    }
    if (result == ESP_OK) {
        operation = "esp_now_register_recv_cb";
        result = esp_now_register_recv_cb(receive);
    }
    if (result != ESP_OK) {
        ESP_LOGE(tag, "%s: %s", operation, esp_err_to_name(result));
        esp_now_deinit();
        return;
    }
    for (unsigned ch = country.schan; ch < country.schan + country.nchan && ch <= 14; ++ch)
        if (ch) allowed |= 1u << ch;
    current = radio.channel();
    const auto now = esp_timer_get_time();
    link.reset(now);
    nextScan = now + IOT_CHANNEL_DWELL_US;
    ready = true;
    ESP_LOGI(tag, "Encrypted STA peer " MACSTR " registered, channel %u",
             MAC2STR(channel::centralMac), unsigned(current));
    ESP_LOGI(tag, "Listening for Central");
#endif
}

void IoT::update()
{
    if (!ready) return;
    const auto now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    if (pending && now - pendingAt >= 1000000) macResult = Mac::Missing;
    const auto mac = macResult;
    const bool lost = overflow;
    if (lost || mac == Mac::Missing) {
        head = count = 0;
        overflow = false;
    }
    portEXIT_CRITICAL(&lock);
    if (mac != macReported) {
        macReported = mac;
        if (mac == Mac::Ack) ESP_LOGI(tag, "ESP-NOW MAC ACK");
        if (mac == Mac::Fail) ESP_LOGW(tag, "ESP-NOW MAC ACK missing");
        if (mac == Mac::Missing) {
            ESP_LOGW(tag, "ESP-NOW send callback timed out; fencing the current link");
            link.reset(now);
            fenceOutputs();
        }
    }
    // Only the outstanding SDK callback can release the unattributable TX slot.
    if (mac == Mac::Missing) return;
    if (lost) {
        ESP_LOGW(tag, "RX queue overflow; restarting handshake");
        link.reset(now);
    }

    if (Expansion::outputsStopped()) {
        link.revokeStation();
        link.revokeClassification();
        link.revokeRequest();
    }
    Packet packet;
    for (unsigned i = 0; i < capacity && read(packet); ++i) {
        if (now - packet.received >= IOT_HEALTH_PERIOD_US) continue;
        uint32_t pingId;
        const auto event = link.receive(packet.data, packet.size, now, &pingId);
        if (event == extension::Event::Hello) {
            nextScan = now + IOT_CHANNEL_DWELL_US;
            if (!helloLogged) {
                helloLogged = true;
                ESP_LOGI(tag, "HELLO received, channel %u", unsigned(current));
            }
        }
        if (event == extension::Event::Malformed && !malformedLogged) {
            malformedLogged = true;
            ESP_LOGW(tag, "Malformed frame from Central");
        }
        if (event == extension::Event::Ping)
            ESP_LOGI(tag, "PING received, ID=%lu", static_cast<unsigned long>(pingId));
    }

    fenceOutputs();
    if (link.connected()) {
        extension::Kind kind;
        const char* name;
        bool high;
        int64_t expiresAt;
        uint32_t cause;
        if (Expansion::report(kind, name, high, link.reportPending(), &expiresAt, &cause))
            link.publish(kind, name, high, expiresAt, cause);
    }
    link.update(now, transmit);
    fenceOutputs();
    if (wasOnline != link.connected()) {
        wasOnline = link.connected();
        if (!wasOnline) helloLogged = offerLogged = statusLogged = malformedLogged = false;
        ESP_LOGI(tag, "%s, channel %u", wasOnline ? "BEAT verified; Central connected" : "Central lost",
                 unsigned(current));
        if (wasOnline && scanning) {
            scanning = false;
            ESP_LOGI(tag, "Channel recovery complete");
        }
    }
    followChannel(now);
    fenceOutputs();
}

bool IoT::publishInput(const char* name, bool value)
{
    return ready && link.publishInput(name, value);
}
