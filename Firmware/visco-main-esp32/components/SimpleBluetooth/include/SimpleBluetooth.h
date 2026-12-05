#pragma once

#include <cstddef>
#include <cstdint>
#include "esp_err.h"
#include "esp_spp_api.h"
#include "esp_gap_bt_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

struct BluetoothMessage {
    char text[128] = {};
    uint32_t session = 0, receivedMs = 0;
};

class SimpleBluetooth {
public:
    enum Role { CLIENT, SERVER };

    bool usePlainProtocol();
    bool setupInstrument(Role role);
    bool send(const char* line, uint32_t expectedSession, bool priority=false, bool onlyIfIdle=false);

    // Cliente: peerAddress = "AA:BB:CC:DD:EE:FF" (MAC BT Classic del servidor).
    // Sin MAC, el cliente descubre ESP32_2 por nombre. El servidor no usa peerAddress.

    bool setup(const char* deviceName, Role role, const char* peerAddress = nullptr);
    bool connect();
    bool connected() const;
    uint32_t session() const; 
    bool send(const char* line);
    bool read(BluetoothMessage& message);
    void update(); 
    void disconnect();
    void end();

private:
    static constexpr size_t LINE_SIZE = sizeof(BluetoothMessage::text);
    static constexpr size_t RX_QUEUE_SIZE = 12;
    static constexpr size_t TX_QUEUE_SIZE = 12;
    static constexpr uint32_t RETRY_MS = 3000;
    static constexpr uint32_t WRITE_TIMEOUT_MS = 3000;
    static constexpr uint32_t HEARTBEAT_MS = 500;
    static constexpr uint32_t LINK_TIMEOUT_MS = 1500;

    static SimpleBluetooth* instance_;
    static void sppCallback(esp_spp_cb_event_t event, esp_spp_cb_param_t* param);
    static void gapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    void onSpp(esp_spp_cb_event_t event, esp_spp_cb_param_t* param);
    void receiveBytes(const uint8_t* data, size_t length);
    void clearSession();
    void receiveLine(const char* line);
    static bool parseMac(const char* text, uint8_t out[6]);

    QueueHandle_t rxQueue_ = nullptr;
    QueueHandle_t txQueue_ = nullptr;
    SemaphoreHandle_t mutex_ = nullptr;

    Role role_ = SERVER;
    uint8_t peer_[6] = {};
    bool peerConfigured_ = false;
    bool peerFound_ = false;
    bool attempted_ = false;
    bool plain_ = false;
    bool paired_ = false;
    bool receivedCR_ = false;
    bool initialized_ = false;
    bool sppReady_ = false;
    bool linkUp_ = false;
    bool ready_ = false;
    bool closing_ = false, waitingOpen_ = false, waitingServer_ = false;
    enum class SppRecovery { Idle, Stop, WaitStopped, Start, WaitStarted };
    SppRecovery recovery_ = SppRecovery::Idle;
    uint32_t lifecycleAt_ = 0, closeAt_ = 0, retryMs_ = 250;
    void attemptFailed(const char* reason);
    bool helloPending_ = false;
    bool connecting_ = false;
    bool writing_ = false;
    bool congested_ = false;
    bool optionalQueued_ = false; // The sole waiting frame may yield to an incoming command or mandatory TX.
    bool stopping_ = false;
    uint32_t handle_ = 0;
    uint32_t lastAttempt_ = 0;
    uint32_t writeStarted_ = 0;
    uint32_t session_ = 0, lastSession_ = 0;
    uint32_t openedAt_ = 0, lastRx_ = 0, lastPing_ = 0, lastHello_ = 0;
    uint32_t lastUpdate_ = 0, sentPing_ = 0, receivedPing_ = 0;
    BluetoothMessage pendingTx_ = {};
    char partial_[LINE_SIZE] = {};
    size_t partialLength_ = 0;
    bool droppingLine_ = false;
};
