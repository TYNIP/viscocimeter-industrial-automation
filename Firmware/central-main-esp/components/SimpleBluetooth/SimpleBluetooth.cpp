#include "SimpleBluetooth.h"
#ifdef ESP_PLATFORM
#include "../../../visc-main-esp/components/SimpleBluetooth/include/ViscPair.h"
#endif

#include <climits>
#include <cstdio>
#include <cstring>
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "nvs_flash.h"

SimpleBluetooth* SimpleBluetooth::instance_ = nullptr;

namespace {
constexpr const char* TAG = "SimpleBluetooth";

uint32_t millis()
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

bool number(const char* text, uint32_t& value)
{
    if (!text || !*text) return false;

    value = 0;
    for (const char* p = text; *p; ++p) {
        if (*p < '0' || *p > '9' || value > (UINT32_MAX - (*p - '0')) / 10)
            return false;

        value = value * 10 + (*p - '0');
    }
    return true;
}
}

bool SimpleBluetooth::parseMac(const char* text, uint8_t out[6])
{
    if (!text || std::strlen(text) != 17) return false;

    unsigned bytes[6];
    for (unsigned i = 0; i < 17; ++i) {
        char c = text[i];
        if (i % 3 == 2) {
            if (c != ':') return false;
        } else if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
                     (c >= 'A' && c <= 'F'))) {
            return false;
        }
    }

    if (std::sscanf(text, "%2x:%2x:%2x:%2x:%2x:%2x", &bytes[0], &bytes[1],
                    &bytes[2], &bytes[3], &bytes[4], &bytes[5]) != 6) return false;

    for (unsigned i = 0; i < 6; ++i) out[i] = static_cast<uint8_t>(bytes[i]);
    return true;
}

bool SimpleBluetooth::usePlainProtocol()
{
    if (attempted_) return false;
    plain_ = true;
    return true;
}

bool SimpleBluetooth::setupInstrument(Role role)
{
#ifdef ESP_PLATFORM
    if (!visc_pair::local(role==SERVER) || !usePlainProtocol()) return false;
    paired_=true;
    return setup(role==SERVER ? "ESP32_2" : "ViscometerRemote",role,
                 role==CLIENT ? "8C:94:DF:92:F4:FA" : nullptr);
#else
    (void)role;
    return false;
#endif
}

bool SimpleBluetooth::setup(const char* deviceName, Role role, const char* peerAddress)
{
    if (attempted_ || instance_ || !deviceName || !*deviceName ||
        std::strlen(deviceName) > 32 || (role != CLIENT && role != SERVER)) return false;

    if (role == CLIENT && peerAddress) {
        if (!parseMac(peerAddress, peer_)) return false;
        peerConfigured_ = true;
    }

    attempted_ = true;
    role_ = role;
    mutex_ = xSemaphoreCreateMutex();
    rxQueue_ = xQueueCreate(RX_QUEUE_SIZE, sizeof(BluetoothMessage));
    txQueue_ = xQueueCreate(TX_QUEUE_SIZE, sizeof(BluetoothMessage));
    if (!mutex_ || !rxQueue_ || !txQueue_) return false;

    // No borrar configuracion persistente si NVS requiere recuperacion.
    if (nvs_flash_init() != ESP_OK) return false;
    if (esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE) return false;
    if (esp_bt_controller_mem_release(ESP_BT_MODE_BLE) != ESP_OK) return false;

    esp_bt_controller_config_t config = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    if (esp_bt_controller_init(&config) != ESP_OK ||
        esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT) != ESP_OK ||
        (
#ifdef ESP_PLATFORM
        paired_ ? visc_pair::init() :
#endif
        esp_bluedroid_init()) != ESP_OK || esp_bluedroid_enable() != ESP_OK) return false;

    instance_ = this;
    if (esp_bt_gap_register_callback(gapCallback) != ESP_OK ||
        esp_spp_register_callback(sppCallback) != ESP_OK ||
        esp_bt_gap_set_device_name(deviceName) != ESP_OK) return false;

    esp_spp_cfg_t sppConfig = {};
    sppConfig.mode = ESP_SPP_MODE_CB;
    sppConfig.enable_l2cap_ertm = true;
    if (esp_spp_enhanced_init(&sppConfig) != ESP_OK) return false;

    initialized_ = true;
    lastUpdate_ = millis();
    lastAttempt_ = lastUpdate_ - RETRY_MS;
    return true;
}

void SimpleBluetooth::sppCallback(esp_spp_cb_event_t event, esp_spp_cb_param_t* param)
{
    if (instance_) instance_->onSpp(event, param);
}

void SimpleBluetooth::gapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* p)
{
    SimpleBluetooth* self = instance_;
    if (!self) return;

#ifdef ESP_PLATFORM
    if (self->paired_ && event==ESP_BT_GAP_PIN_REQ_EVT) {
        visc_pair::pin(self->role_==SERVER,p);
        return;
    }
#endif
    xSemaphoreTake(self->mutex_, portMAX_DELAY);
    if (event == ESP_BT_GAP_DISC_RES_EVT && self->connecting_ && !self->peerFound_) {
        for (int i = 0; i < p->disc_res.num_prop; ++i) {
            const auto& property = p->disc_res.prop[i];
            uint8_t* name = nullptr;
            uint8_t length = 0;

            if (property.type == ESP_BT_GAP_DEV_PROP_BDNAME) {
                name = static_cast<uint8_t*>(property.val);
                length = strnlen(reinterpret_cast<char*>(name), property.len);
            } else if (property.type == ESP_BT_GAP_DEV_PROP_EIR) {
                name = esp_bt_gap_resolve_eir_data(static_cast<uint8_t*>(property.val),
                                                  ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &length);
            }

            if (name && length == 7 && std::memcmp(name, "ESP32_2", 7) == 0) {
                std::memcpy(self->peer_, p->disc_res.bda, sizeof(self->peer_));
                self->peerFound_ = self->peerConfigured_ = true;
                esp_bt_gap_cancel_discovery();
                break;
            }
        }
    } else if (event == ESP_BT_GAP_DISC_STATE_CHANGED_EVT && self->connecting_ &&
               p->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
        if (!self->peerFound_ || esp_spp_start_discovery(self->peer_) != ESP_OK)
            self->connecting_ = false;
    }
    xSemaphoreGive(self->mutex_);
}

// El llamador mantiene mutex_. El buffer TX conserva su direccion durante WRITE_EVT.
void SimpleBluetooth::clearSession()
{
    linkUp_ = ready_ = connecting_ = writing_ = congested_ = false;
    helloPending_ = closing_ = waitingOpen_ = false;
    handle_ = session_ = 0;
    partialLength_ = 0;
    receivedCR_ = droppingLine_ = false;
    sentPing_ = receivedPing_ = 0;
    xQueueReset(rxQueue_);
    xQueueReset(txQueue_);
}

void SimpleBluetooth::attemptFailed(const char* reason)
{
    connecting_ = waitingOpen_ = false;
    if (!paired_) return;
    lastAttempt_ = millis();
    retryMs_ = retryMs_ < 2000 ? retryMs_ * 2 : 2000;
    ESP_LOGW(TAG, "BT_RETRY reason=%s delay_ms=%u", reason, unsigned(retryMs_));
}

void SimpleBluetooth::onSpp(esp_spp_cb_event_t event, esp_spp_cb_param_t* p)
{
    xSemaphoreTake(mutex_, portMAX_DELAY);
    // UNINIT is the SDK barrier after all old RFCOMM connections close.
    if (recovery_ != SppRecovery::Idle) {
        if (event == ESP_SPP_UNINIT_EVT && recovery_ == SppRecovery::WaitStopped) {
            if (p->uninit.status == ESP_SPP_SUCCESS) {
                clearSession();
                recovery_ = SppRecovery::Start;
            } else recovery_ = SppRecovery::Stop;
            lifecycleAt_ = millis() - 500;
        } else if (event == ESP_SPP_INIT_EVT && recovery_ == SppRecovery::WaitStarted) {
            recovery_ = p->init.status == ESP_SPP_SUCCESS ? SppRecovery::Idle : SppRecovery::Start;
        }
        if (recovery_ != SppRecovery::Idle) { xSemaphoreGive(mutex_); return; }
    }
    switch (event) {
    case ESP_SPP_INIT_EVT:
        if (paired_ && p->init.status != ESP_SPP_SUCCESS) {
            recovery_=SppRecovery::Start; lifecycleAt_=millis(); break;
        }
        if (paired_ && role_==SERVER) { waitingServer_=true; lifecycleAt_=millis(); }
        if (p->init.status != ESP_SPP_SUCCESS) break;
        if (role_ == SERVER) {
            esp_spp_start_srv(
#ifdef ESP_PLATFORM
                paired_ ? (ESP_SPP_SEC_AUTHENTICATE|ESP_SPP_SEC_ENCRYPT|ESP_SPP_SEC_IN_16_DIGITS) :
#endif
                ESP_SPP_SEC_NONE, ESP_SPP_ROLE_SLAVE, 0, "ViscosimeterSPP");
        } else {
            sppReady_ = true;
        }
        break;

    case ESP_SPP_START_EVT:
        if (paired_ && p->start.status==ESP_SPP_SUCCESS) waitingServer_=false;
        sppReady_ = p->start.status == ESP_SPP_SUCCESS;
        if (sppReady_)
            esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        break;

    case ESP_SPP_DISCOVERY_COMP_EVT:
        if (role_ != CLIENT || !connecting_ || waitingOpen_) break;
        if (p->disc_comp.status != ESP_SPP_SUCCESS || !p->disc_comp.scn_num ||
            esp_spp_connect(
#ifdef ESP_PLATFORM
                paired_ ? (ESP_SPP_SEC_AUTHENTICATE|ESP_SPP_SEC_ENCRYPT) :
#endif
                ESP_SPP_SEC_NONE, ESP_SPP_ROLE_MASTER,
                            p->disc_comp.scn[0], peer_) != ESP_OK) attemptFailed("discovery_or_connect");
        else waitingOpen_ = true;
        break;

    case ESP_SPP_CL_INIT_EVT:
        if (waitingOpen_ && p->cl_init.status != ESP_SPP_SUCCESS) attemptFailed("connect_init");
        break;

    case ESP_SPP_OPEN_EVT:
    case ESP_SPP_SRV_OPEN_EVT: {
        bool server = event == ESP_SPP_SRV_OPEN_EVT;
        uint32_t handle = server ? p->srv_open.handle : p->open.handle;
        if ((server ? p->srv_open.status : p->open.status) != ESP_SPP_SUCCESS) {
            if (!server && waitingOpen_) attemptFailed("open");
            break;
        }
        if (!handle) {
            ESP_LOGW(TAG, "BT_OPEN rejected reason=invalid_handle");
            connecting_ = false;
            break;
        }
#ifdef ESP_PLATFORM
        if (paired_ && (!handle || (!server && !waitingOpen_) || server != (role_==SERVER) || !visc_pair::peer(server,server ? p->srv_open.rem_bda : p->open.rem_bda))) {
            esp_spp_disconnect(handle);
            break;
        }
#endif
        if (linkUp_ || stopping_) {
            ESP_LOGW(TAG, "BT_CLOSE_REQ reason=duplicate_or_stopping handle=%lu", (unsigned long)handle);
            esp_spp_disconnect(handle);
            break;
        }

        clearSession();
        retryMs_ = 250;
        handle_ = handle;
        linkUp_ = true;
        openedAt_ = lastRx_ = millis();
        lastHello_ = openedAt_ - HEARTBEAT_MS;
        lastPing_ = openedAt_;
        if (role_ == SERVER || plain_) {
            session_ = esp_random() & INT32_MAX;
            if (!session_) session_ = 1;
            if (session_ == lastSession_) session_ = session_ == INT32_MAX ? 1 : session_ + 1;
            lastSession_ = session_;
        }
        if (plain_) ready_ = true;
        ESP_LOGI(TAG, "BT_OPEN role=%s plain=%u handle=%lu", role_ == SERVER ? "SERVER" : "CLIENT",
                 unsigned(plain_), (unsigned long)handle_);
        break;
    }

    case ESP_SPP_CLOSE_EVT:
        ESP_LOGI(TAG, "BT_CLOSED handle=%lu status=%d port_status=%lu async=%u",
                 (unsigned long)p->close.handle, int(p->close.status),
                 (unsigned long)p->close.port_status, unsigned(p->close.async));
        if (p->close.handle == handle_) clearSession();
        break;

    case ESP_SPP_DATA_IND_EVT:
        if (linkUp_ && p->data_ind.handle == handle_)
            receiveBytes(p->data_ind.data, p->data_ind.len);
        break;

    case ESP_SPP_WRITE_EVT:
        if (writing_ && !closing_ && linkUp_ && p->write.handle == handle_) {
            writing_ = false;
            congested_ = p->write.cong;
            if (p->write.status != ESP_SPP_SUCCESS ||
                p->write.len != std::strlen(pendingTx_.text)) {
                ready_ = false;
                if (!closing_) closeAt_ = millis();
                closing_ = true;
                ESP_LOGW(TAG, "BT_CLOSE_REQ reason=write_result handle=%lu status=%d",
                         (unsigned long)handle_, int(p->write.status));
                esp_spp_disconnect(handle_);
            }
        }
        break;

    case ESP_SPP_CONG_EVT:
        if (p->cong.handle == handle_) congested_ = p->cong.cong;
        break;

    default:
        break;
    }
    xSemaphoreGive(mutex_);
}

void SimpleBluetooth::receiveLine(const char* line)
{
    uint32_t value = 0;
    uint32_t now = millis();
    if (closing_) return;
    if (!plain_ && ready_ && now - lastRx_ >= LINK_TIMEOUT_MS) {
        ready_ = false;
        if (!closing_) closeAt_ = millis();
        closing_ = true;
        ESP_LOGW(TAG, "BT_CLOSE_REQ reason=rx_timeout handle=%lu", (unsigned long)handle_);
        esp_spp_disconnect(handle_);
        return;
    }

    if (!plain_ && !std::strncmp(line, "HELLO,1,", 8)) {
        if (!number(line + 8, value) || !value || value > INT32_MAX) return;

        if (role_ == CLIENT && !session_) session_ = value;
        if (value != session_) return;
        if (!ready_) lastRx_ = now;
        ready_ = true;
        if (role_ == CLIENT) helloPending_ = true;
        return;
    }

    if (!plain_ && !std::strncmp(line, "PING,", 5)) {
        const char* comma = std::strchr(line + 5, ',');
        if (!comma || comma - (line + 5) > 10) return;

        char token[11] = {};
        std::memcpy(token, line + 5, comma - (line + 5));
        uint32_t counter = 0;
        if (ready_ && number(token, value) && value == session_ &&
            number(comma + 1, counter) && counter > receivedPing_) {
            receivedPing_ = counter;
            lastRx_ = now;
        }
        return;
    }

    if (!ready_ || (!plain_ && now - lastRx_ >= LINK_TIMEOUT_MS)) return;

    if (plain_) {
        lastRx_ = now; // Marca de RX; el silencio no invalida SPP en modo sencillo.
    } else {
        const char* header = std::strchr(line, '=');
        if (!header || std::strncmp(header, "=1,", 3)) return;
        const char* comma = std::strchr(header + 3, ',');
        if (!comma || comma - (header + 3) > 10) return;

        char token[11] = {};
        std::memcpy(token, header + 3, comma - (header + 3));
        if (!number(token, value) || value != session_) return;
    }

    BluetoothMessage message;
    message.session = session_;
    message.receivedMs = now;
    std::strcpy(message.text, line);
    if (xQueueSend(rxQueue_, &message, 0) != pdTRUE) {
        // Cancelar la sesion antes de ejecutar una cola incompleta de comandos.
        ready_ = false;
        if (!closing_) closeAt_ = millis();
        closing_ = true;
        ESP_LOGW(TAG, "BT_CLOSE_REQ reason=rx_overflow handle=%lu", (unsigned long)handle_);
        esp_spp_disconnect(handle_);
    }
}

void SimpleBluetooth::receiveBytes(const uint8_t* bytes, size_t length)
{
    for (size_t i = 0; i < length; ++i) {
        unsigned char c = bytes[i];
        if (c == '\n') {
            if (!droppingLine_ && partialLength_) {
                partial_[partialLength_] = '\0';
                receiveLine(partial_);
            }
            partialLength_ = 0;
            receivedCR_ = droppingLine_ = false;
        } else if (c == '\r') {
            if (receivedCR_) droppingLine_=true;
            receivedCR_=true;
        } else if (!droppingLine_) {
            if (receivedCR_ || c < 32 || c > 126 || partialLength_ >= LINE_SIZE - 2) {
                droppingLine_ = true;
                partialLength_ = 0;
            } else {
                partial_[partialLength_++] = static_cast<char>(c);
            }
        }
    }
}

uint32_t SimpleBluetooth::session() const
{
    if (!mutex_) return 0;

    xSemaphoreTake(mutex_, portMAX_DELAY);
    uint32_t now = millis();
    uint32_t value = linkUp_ && handle_ && ready_ && !closing_ &&
        (plain_ || now - lastRx_ < LINK_TIMEOUT_MS) &&
        now - lastUpdate_ < LINK_TIMEOUT_MS ? session_ : 0;
    xSemaphoreGive(mutex_);
    return value;
}

bool SimpleBluetooth::connected() const
{
    return session() != 0;
}

bool SimpleBluetooth::connect()
{
    if (!initialized_ || role_ != CLIENT) return false;

    xSemaphoreTake(mutex_, portMAX_DELAY);
    if (!sppReady_ || linkUp_ || connecting_ || stopping_) {
        xSemaphoreGive(mutex_);
        return false;
    }

    connecting_ = true;
    peerFound_ = false;
    lastAttempt_ = millis();
    esp_err_t error = peerConfigured_ ? esp_spp_start_discovery(peer_) :
        esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 4, 0);
    if (error != ESP_OK) attemptFailed("discovery_start");
    else if (paired_) ESP_LOGI(TAG, "BT_DISCOVERY started");
    xSemaphoreGive(mutex_);
    return error == ESP_OK;
}

bool SimpleBluetooth::send(const char* line)
{
    return send(line,session());
}

bool SimpleBluetooth::send(const char* line,uint32_t expectedSession,bool priority)
{
    if (!line || !expectedSession || !mutex_) return false;

    size_t length = strnlen(line, LINE_SIZE);
    if (!length || length > LINE_SIZE - 2) return false;

    BluetoothMessage message;
    for (size_t i = 0; i < length; ++i) {
        unsigned char c = line[i];
        if (c < 32 || c > 126) return false;
        message.text[i] = static_cast<char>(c);
    }
    message.text[length] = '\n';

    xSemaphoreTake(mutex_, portMAX_DELAY);
    const bool current=ready_ && !closing_ && session_==expectedSession && millis()-lastUpdate_<LINK_TIMEOUT_MS;
    if (priority && current) xQueueReset(txQueue_);
    bool queued = current && xQueueSend(txQueue_, &message, 0) == pdTRUE;
    xSemaphoreGive(mutex_);
    return queued;
}

bool SimpleBluetooth::read(BluetoothMessage& message)
{
    if (!connected()) return false;

    xSemaphoreTake(mutex_, portMAX_DELAY);
    bool available = ready_ && xQueueReceive(rxQueue_, &message, 0) == pdTRUE;
    xSemaphoreGive(mutex_);
    return available;
}

void SimpleBluetooth::update()
{
    if (!initialized_) return;

    uint32_t now = millis();
    xSemaphoreTake(mutex_, portMAX_DELAY);
    if (paired_ && !stopping_ && recovery_ == SppRecovery::Idle &&
        ((waitingServer_ && now-lifecycleAt_>=3000) || (closing_ && now-closeAt_ >= LINK_TIMEOUT_MS) || (connecting_ && now-lastAttempt_ >= 3000))) {
        ESP_LOGW(TAG, "BT_RECOVERY reason=%s", closing_ ? "missing_close" : waitingServer_ ? "server_start_timeout" : "attempt_timeout");
        ready_ = sppReady_ = waitingServer_ = false;
        recovery_ = SppRecovery::Stop;
        lifecycleAt_ = now-500;
    }
    if (recovery_ != SppRecovery::Idle) {
        lastUpdate_ = now;
        const auto action = recovery_;
        if (now-lifecycleAt_ >= 500 && (action==SppRecovery::Stop || action==SppRecovery::Start)) {
            lifecycleAt_ = now;
            const auto waiting = action==SppRecovery::Stop ? SppRecovery::WaitStopped : SppRecovery::WaitStarted;
            recovery_ = waiting;
            xSemaphoreGive(mutex_);
            esp_spp_cfg_t cfg = {};
            cfg.mode = ESP_SPP_MODE_CB;
            cfg.enable_l2cap_ertm = true;
            const auto err = action==SppRecovery::Stop ? esp_spp_deinit() : esp_spp_enhanced_init(&cfg);
            if (err != ESP_OK) {
                xSemaphoreTake(mutex_,portMAX_DELAY);
                if (recovery_==waiting) recovery_=action;
                xSemaphoreGive(mutex_);
            }
            return;
        }
        if (now-lifecycleAt_ >= 10000) {
            ESP_LOGW(TAG, "BT_RECOVERY waiting for SPP lifecycle callback");
            lifecycleAt_ = now;
        }
        xSemaphoreGive(mutex_);
        return;
    }
    if (closing_) {
        lastUpdate_ = now;
        xSemaphoreGive(mutex_);
        return;
    }

    const char* reason = nullptr;
    if (linkUp_) {
        if (now - lastUpdate_ >= LINK_TIMEOUT_MS) reason = "update_timeout";
        else if (!plain_ && ready_ && now - lastRx_ >= LINK_TIMEOUT_MS) reason = "rx_timeout";
        else if (!ready_ && now - openedAt_ >= 5000) reason = "handshake_timeout";
        else if (writing_ && now - writeStarted_ >= WRITE_TIMEOUT_MS) reason = "write_timeout";
    }
    lastUpdate_ = now;
    if (reason) {
        xSemaphoreGive(mutex_);
        disconnect(reason);
        return;
    }

    if (connecting_ && now - lastAttempt_ >= 20000) {
        connecting_ = false;
        esp_bt_gap_cancel_discovery();
    }
    bool retry = role_ == CLIENT && !stopping_ && !linkUp_ && !connecting_ &&
        now - lastAttempt_ >= (paired_ ? retryMs_ : RETRY_MS);
    if (!linkUp_ || writing_ || congested_) {
        xSemaphoreGive(mutex_);
        if (retry) connect();
        return;
    }

    if (plain_) {
        if (!ready_ || xQueueReceive(txQueue_, &pendingTx_, 0) != pdTRUE) {
            xSemaphoreGive(mutex_);
            return;
        }
    } else if (helloPending_ || (role_ == SERVER && !ready_ && now - lastHello_ >= HEARTBEAT_MS)) {
        std::snprintf(pendingTx_.text, LINE_SIZE, "HELLO,1,%lu\n", (unsigned long)session_);
        helloPending_ = false;
        lastHello_ = now;
    } else if (ready_ && now - lastPing_ >= HEARTBEAT_MS) {
        if (sentPing_ == UINT32_MAX) {
            xSemaphoreGive(mutex_);
            disconnect("ping_counter_exhausted");
            return;
        }
        std::snprintf(pendingTx_.text, LINE_SIZE, "PING,%lu,%lu\n",
                      (unsigned long)session_, (unsigned long)++sentPing_);
        lastPing_ = now;
    } else if (!ready_ || xQueueReceive(txQueue_, &pendingTx_, 0) != pdTRUE) {
        xSemaphoreGive(mutex_);
        return;
    }

    writing_ = true;
    writeStarted_ = now;
    const auto handle=handle_, generation=session_;
    const auto length=std::strlen(pendingTx_.text);
    xSemaphoreGive(mutex_);
    if (esp_spp_write(handle,length,reinterpret_cast<uint8_t*>(pendingTx_.text)) != ESP_OK) {
        xSemaphoreTake(mutex_,portMAX_DELAY);
        const bool current=linkUp_ && handle==handle_ && session_==generation && !closing_;
        if (current) {
            ready_=false; closing_=true; closeAt_=millis();
            ESP_LOGW(TAG,"BT_CLOSE_REQ reason=write_failed handle=%lu",(unsigned long)handle);
        }
        xSemaphoreGive(mutex_);
        if (current) esp_spp_disconnect(handle);
    }
}

void SimpleBluetooth::disconnect()
{
    disconnect("requested");
}

void SimpleBluetooth::disconnect(const char* reason)
{
    if (!initialized_) return;

    xSemaphoreTake(mutex_, portMAX_DELAY);
    uint32_t handle = handle_;
    if (handle) {
        ESP_LOGW(TAG, "BT_CLOSE_REQ reason=%s handle=%lu", reason, (unsigned long)handle);
        ready_ = false;
        if (!closing_) closeAt_ = millis();
        closing_ = true;
        xQueueReset(rxQueue_);
        xQueueReset(txQueue_);
    } else {
        clearSession();
    }
    xSemaphoreGive(mutex_);
    esp_bt_gap_cancel_discovery();
    if (handle) esp_spp_disconnect(handle);
}

void SimpleBluetooth::end()
{
    if (!initialized_) return;

    xSemaphoreTake(mutex_, portMAX_DELAY);
    stopping_ = true;
    xSemaphoreGive(mutex_);
    disconnect("end");
    // Los callbacks siguen registrados: conservar la instancia hasta apagar.
}
