#include "VisionCommunication.h"
#include "ChannelRadio.h"
#include "ChannelTransaction.h"
#include "config/communication_config.h"

#include <cstring>
#include <type_traits>

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/task.h"

extern "C" {
#include "Vision.h"
}

namespace {
constexpr char TAG[] = "VisionCommunication";
constexpr size_t SECTION_COUNT = 3;
constexpr uint8_t UNKNOWN_SECTION = 3;
constexpr uint32_t TX_STACK_BYTES = 3072;
constexpr TickType_t TX_INTERVAL = pdMS_TO_TICKS(VISION_TX_INTERVAL_MS);
constexpr TickType_t WARNING_INTERVAL = pdMS_TO_TICKS(5000);
static_assert(ROI_COUNT == SECTION_COUNT * 2 && TX_INTERVAL > 0);

channel::Radio espNow;
channel::Session session(channel::Role::camera);
channel::Transaction transaction(channel::Role::camera);
portMUX_TYPE coordination_lock = portMUX_INITIALIZER_UNLOCKED;
uint32_t request_id;
uint8_t radio_channel;
bool claimed;
vision_configuration_operation_t claimed_operation;
vision_configuration_poll_t poll_work;
vision_radio_owner_t radio_owner;
bool radio_work;
vision_auto_ready_t auto_ready;
vision_network_start_t auto_start;
vision_configuration_poll_t auto_poll;
vision_network_target_t auto_select;
vision_network_progress_t auto_progress;
int64_t next_auto;
int64_t auto_backoff = 5000000;
uint8_t verified_channel;
int64_t search_at;
unsigned search_position;
int64_t backoff = 5000000;
uint8_t search_channels[14];
unsigned search_count;

constexpr int64_t handoff_timeout = 3000000;
constexpr int64_t queuedManualTimeout = 65000000;
constexpr uint32_t automaticCookie = UINT32_MAX;
struct NetworkRequest {
    uint32_t cookie{}, transaction_id{}, grant_generation{};
    uint64_t grant_boot{};
    int64_t deadline{};
    uint8_t target{};
    vision_configuration_operation_t operation{};
    vision_network_start_t start{};
    vision_configuration_poll_t poll{};
    vision_network_progress_t progress{};
    vision_network_target_t after_scan{};
    vision_network_stage_t stage{};
    bool released{}, handoff_failed{}, launched{}, revoked{}, confirmed{}, confirmation_ok{}, automatic{};
};
NetworkRequest network, queuedManual;
uint16_t radio_allowed;
uint8_t central_channel;
int64_t central_channel_at = -1;
uint32_t central_sequence;
uint64_t central_boot;
uint64_t camera_boot;
uint32_t central_generation;

void note_central(const channel::Message& message, int64_t received, int64_t now, uint8_t actual)
{
    const auto boot = session.peerBoot();
    const auto generation = session.generation();
    if (central_boot != boot || central_generation != generation) {
        central_boot = boot;
        central_generation = generation;
        central_sequence = 0;
        central_channel_at = -1;
    }
    if (session.synchronized(now) && message.sender == boot && message.receiver == camera_boot &&
        message.session == generation &&
        message.current == actual && received >= 0 && received <= now &&
        now - received < channel::leaseDuration && message.sequence > central_sequence) {
        central_sequence = message.sequence;
        central_channel = actual;
        central_channel_at = received;
    }
}

bool transactionAuthorized(int64_t now)
{
    const bool automatic = transaction.automatic();
    return session.authorized(now, automatic) ||
        (transaction.scanGrace(now) && session.permissionSeen(automatic));
}

// Runs in vision_tx. Reserve/release can run concurrently, but only this task starts work.
void service_network(int64_t now, uint8_t actual)
{
    NetworkRequest action;
    auto stage = VISION_NETWORK_QUEUED;
    bool launch = false;
    bool resolve = false;
    bool done = false;
    portENTER_CRITICAL(&coordination_lock);
    if (queuedManual.cookie) {
        const bool authorized = session.authorized(now) && queuedManual.grant_boot == session.peerBoot() &&
                                queuedManual.grant_generation == session.generation();
        if (!authorized || queuedManual.handoff_failed || now >= queuedManual.deadline) {
            action = queuedManual;
            queuedManual = {};
            stage = !authorized ? VISION_NETWORK_CANCELLED : action.handoff_failed
                ? VISION_NETWORK_HANDOFF_FAILED : VISION_NETWORK_ADMISSION_TIMEOUT;
            portEXIT_CRITICAL(&coordination_lock);
            action.progress(action.cookie, stage);
            return;
        }
        if (!network.cookie && !claimed && !transaction.active()) {
            network = queuedManual;
            network.deadline = now + handoff_timeout;
            queuedManual = {};
        }
    }
    if (network.cookie) {
        const bool admitted = network.transaction_id ? transactionAuthorized(now)
                                                     : session.authorized(now, network.automatic);
        network.revoked |= !admitted || network.grant_boot != session.peerBoot() ||
                           network.grant_generation != session.generation();
        const bool authorized = !network.revoked;
        if (network.automatic && queuedManual.released && !network.launched && !transaction.switching() &&
            !transaction.started()) network.revoked = true;
        if (!network.transaction_id) {
            if (network.revoked || network.handoff_failed || now >= network.deadline) {
                stage = network.revoked ? VISION_NETWORK_CANCELLED : network.handoff_failed
                        ? VISION_NETWORK_HANDOFF_FAILED : VISION_NETWORK_ADMISSION_TIMEOUT;
                done = true;
            } else if (network.released && !radio_work && actual &&
                       (!network.target || channel::allowed(network.target, radio_allowed))) {
                const uint8_t target = network.target ? network.target : actual;
                const auto operation = target != actual ? VISION_CONFIG_CHANNEL : network.operation;
                if (request_id != UINT32_MAX &&
                    transaction.begin(static_cast<channel::Operation>(operation), target, request_id + 1,
                                      now, network.automatic)) {
                    network.transaction_id = ++request_id;
                    network.deadline = now + (operation == VISION_CONFIG_CHANNEL ? 8000000 : 3000000);
                    network.operation = operation;
                    stage = VISION_NETWORK_AUTHORIZING;
                } else {
                    stage = VISION_NETWORK_COORDINATION_FAILED;
                    done = true;
                }
            } else if (network.released) {
                stage = VISION_NETWORK_AUTHORIZING;
            }
        } else if (!transaction.active() && !radio_work) {
            stage = network.revoked ? VISION_NETWORK_CANCELLED : !network.confirmed
                ? VISION_NETWORK_COORDINATION_FAILED : network.confirmation_ok
                ? VISION_NETWORK_COMPLETE : VISION_NETWORK_FAILED;
            if (network.automatic && queuedManual.cookie && network.after_scan)
                stage = VISION_NETWORK_CANCELLED;
            resolve = stage == VISION_NETWORK_COMPLETE && network.after_scan;
            done = !resolve;
            if (resolve) stage = VISION_NETWORK_AUTHORIZING;
        } else if (network.launched) {
            stage = claimed ? (transaction.executingAllowed(now) && authorized
                        ? VISION_NETWORK_EXECUTING : VISION_NETWORK_RECOVERING) : VISION_NETWORK_FINALIZING;
        } else if (network.revoked || now >= network.deadline || transaction.faulted()) {
            transaction.abandon(now);
            stage = VISION_NETWORK_RECOVERING;
        } else if (transaction.executingAllowed(now) && authorized) {
            network.launched = claimed = true;
            claimed_operation = network.operation;
            stage = VISION_NETWORK_EXECUTING;
            launch = true;
        } else if (transaction.switching()) {
            stage = actual == transaction.destination() ? VISION_NETWORK_SYNCHRONIZING : VISION_NETWORK_SWITCHING;
        } else if (transaction.needsPreparation()) {
            stage = VISION_NETWORK_PREPARING;
        } else {
            stage = VISION_NETWORK_AUTHORIZING;
        }

        if (done || launch || resolve || stage != network.stage) {
            action = network;
            network.stage = stage;
        }
        if (done) {
            if (network.automatic) next_auto = now + auto_backoff;
            network = {};
        }
    }
    portEXIT_CRITICAL(&coordination_lock);
    if (!action.cookie) return;
    if (resolve) {
        // Keep the reservation while reading fresh scan results without the coordinator lock.
        const uint8_t target = action.after_scan(action.cookie);
        portENTER_CRITICAL(&coordination_lock);
        if (target) {
            network.target = target;
            network.operation = VISION_CONFIG_CONNECT;
            network.after_scan = nullptr;
            network.transaction_id = 0;
            network.launched = network.confirmed = network.confirmation_ok = false;
            network.deadline = now + handoff_timeout;
        } else {
            network = {};
            stage = VISION_NETWORK_FAILED;
        }
        portEXIT_CRITICAL(&coordination_lock);
    }
    action.progress(action.cookie, stage);
    if (launch) {
        if (action.start(action.cookie) == ESP_OK) vision_configuration_follow(action.poll);
        else vision_configuration_finish(false);
    }
}

void recover_radio(vision_radio_owner_t owner, uint8_t actual, uint8_t target, uint16_t allowed, int64_t now)
{
    if (now < search_at || !owner) return;
    // An associated AP owns the channel. A missing Central must not tear down the WAN.
    wifi_ap_record_t attached;
    if (esp_wifi_sta_get_ap_info(&attached)==ESP_OK) {
        search_count=search_position=0;
        search_at=now+2000000;
        return;
    }
    if (!search_count) {
        uint16_t used = 0;
        const auto add = [&](uint8_t channel) {
            if (channel::allowed(channel, allowed) && !(used & (1u << channel))) {
                search_channels[search_count++] = channel;
                used |= 1u << channel;
            }
        };
        add(actual);
        add(target);
        add(verified_channel);
        add(VISION_ESPNOW_CHANNEL);
        for (uint8_t candidate = 1; candidate <= 14; ++candidate) add(candidate);
    }
    if (!search_count || search_position == search_count) {
        search_position = search_count = 0;
        search_at = now + backoff;
        backoff = backoff < 30000000 ? 2 * backoff : 60000000;
        return;
    }
    const uint8_t candidate = search_channels[search_position];
    if (candidate != actual && (!espNow.transmitIdle() || owner(candidate, true) == VISION_RADIO_WAIT)) return;
    ++search_position;
    search_at = now + 2000000;
}

void service_coordination(int64_t now)
{
    espNow.service(now);
    const auto actual = espNow.current();
    const auto allowed = espNow.allowedChannels();
    if (espNow.takeFailedHeartbeat()) {
        portENTER_CRITICAL(&coordination_lock);
        session.retryHeartbeat(now);
        portEXIT_CRITICAL(&coordination_lock);
    }
    if (espNow.overflowed()) {
        portENTER_CRITICAL(&coordination_lock);
        session.invalidate();
        portEXIT_CRITICAL(&coordination_lock);
    }
    channel::Packet packet;
    for (unsigned i = 0; i < 8 && espNow.control(packet); ++i) {
        channel::Message message;
        if (!channel::decode(message, packet.data, packet.size, packet.source, channel::Role::central, allowed))
            continue;
        const uint32_t challenge = message.type == channel::Type::hello ? esp_random() : 0;
        portENTER_CRITICAL(&coordination_lock);
        if (message.type == channel::Type::hello || message.type == channel::Type::status) {
            const auto previous = session.generation();
            session.observe(message, packet.received, now, actual, challenge);
            if (previous && previous != session.generation()) transaction.peerRebooted();
            if (network.cookie && (!(network.transaction_id ? transactionAuthorized(now)
                                                            : session.authorized(now, network.automatic)) ||
                                   network.grant_boot != session.peerBoot() ||
                                   network.grant_generation != session.generation())) network.revoked = true;
            if (message.type == channel::Type::status) note_central(message, packet.received, now, actual);
        } else if (session.accept(message, packet.received, now, actual)) {
            const bool finishing = network.launched && !claimed && transaction.active() && transaction.quiescent();
            transaction.observe(message, transactionAuthorized(now) && !network.revoked, now);
            note_central(message, packet.received, now, actual);
            if (finishing && !transaction.active() && message.type == channel::Type::confirm &&
                message.transaction == network.transaction_id) {
                network.confirmed = true;
                network.confirmation_ok = (message.detail & channel::resultMask) == channel::success;
            }
        }
        portEXIT_CRITICAL(&coordination_lock);
    }

    portENTER_CRITICAL(&coordination_lock);
    const auto owner = radio_owner;
    const auto canAuto = auto_ready;
    const bool radio_permitted = transactionAuthorized(now) && !network.revoked;
    const bool preparing = radio_permitted && transaction.needsPreparation();
    const uint8_t retune = radio_permitted ? transaction.requestedChannel(now) : 0;
    const uint8_t target = transaction.destination();
    const bool synchronized = session.synchronized(now);
    const bool peerPresent = session.synchronized(now);
    const bool findCentral = !peerPresent && (!transaction.active() || transaction.requiresRecovery()) && !claimed;
    portEXIT_CRITICAL(&coordination_lock);

    static bool hadSession;
    if (peerPresent != hadSession) {
        ESP_LOGI(TAG, "Central radio session %s on channel %u", peerPresent ? "established" : "lost", unsigned(actual));
        hadSession=peerPresent;
    }
    bool pauseTransmit = false;
    if (owner && (preparing || retune) && (!retune || espNow.transmitIdle())) {
        const int outcome = owner(target, retune != 0);
        radio_work = outcome == VISION_RADIO_WAIT;
        pauseTransmit = retune != 0;
        if (!radio_work) {
            portENTER_CRITICAL(&coordination_lock);
            if (preparing) transaction.prepared(outcome == VISION_RADIO_READY, now);
            else transaction.retuned(outcome == VISION_RADIO_READY, now);
            portEXIT_CRITICAL(&coordination_lock);
        }
    } else if (findCentral) {
        recover_radio(owner, actual, target, allowed, now);
        radio_work = owner && owner(0, false) == VISION_RADIO_WAIT;
        pauseTransmit = radio_work;
    } else {
        if (owner) radio_work = owner(0, false) == VISION_RADIO_WAIT;
        if (synchronized && !radio_work) {
            verified_channel = actual;
            search_at = now + 2000000;
            search_count = search_position = 0;
            backoff = 5000000;
        }
    }


    channel::Message message;
    uint8_t wire[channel::wireSize];
    portENTER_CRITICAL(&coordination_lock);
    radio_channel = actual;
    radio_allowed = allowed;
    if (transaction.requiresRecovery() && synchronized && !radio_work) transaction.recovered();
    const bool authorized = transactionAuthorized(now) && !network.revoked;
    if (!claimed && transaction.started() && (!authorized || !transaction.executingAllowed(now)))
        transaction.finish(false, now);
    transaction.service(authorized, session.synchronized(now), now);
    const auto poll = poll_work;
    const auto operation = claimed_operation;
    const bool execution_allowed = authorized && transaction.executingAllowed(now);
    const bool askAuto = session.authorized(now, true) && !radio_work && !network.cookie &&
                         !queuedManual.cookie && !claimed && !transaction.active() && now >= next_auto;
    const bool slot = espNow.transmitIdle();
    const bool send = !pauseTransmit && slot && (session.outbound(message, now, actual, false, transaction.quiescent() && !radio_work && !network.cookie,
                                        false, transaction.scanGrace(now)) ||
                      (transaction.outbound(message, now) && session.stamp(message, now, actual)));
    portEXIT_CRITICAL(&coordination_lock);
    if (send && channel::encode(wire, message, channel::Role::camera, allowed))
        espNow.send(wire, sizeof(wire), now);

    if (askAuto && canAuto && canAuto()) {
        portENTER_CRITICAL(&coordination_lock);
        if (!network.cookie && !queuedManual.cookie && !claimed && !transaction.active() &&
            session.authorized(now, true) && auto_start && auto_poll && auto_select && auto_progress) {
            network.cookie = automaticCookie;
            network.grant_boot = session.peerBoot();
            network.grant_generation = session.generation();
            network.operation = VISION_CONFIG_SCAN;
            network.start = auto_start;
            network.poll = auto_poll;
            network.after_scan = auto_select;
            network.progress = auto_progress;
            network.released = network.automatic = true;
            network.deadline = now + handoff_timeout;
            next_auto = now + auto_backoff;
            auto_backoff = auto_backoff < 30000000 ? 2 * auto_backoff : 60000000;
        }
        portEXIT_CRITICAL(&coordination_lock);
    }

    bool success = false;
    if (poll && poll(execution_allowed, &success)) {
        success &= execution_allowed;
        if (success && operation == VISION_CONFIG_CHANNEL) success = channel::saveChannel(actual);
        if (success && operation != VISION_CONFIG_SCAN) {
            portENTER_CRITICAL(&coordination_lock);
            auto_backoff = 5000000;
            portEXIT_CRITICAL(&coordination_lock);
        }
        vision_configuration_finish(success);
    }
    service_network(now, actual);
}

using RoiState = std::underlying_type_t<vision_state_t>;

RoiState roi_state(const vision_state_t &state)
{
    // Read the C representation without interpreting unexpected values as enum members.
    RoiState value;
    std::memcpy(&value, &state, sizeof(value));
    return value;
}

uint8_t section_state(bool available, RoiState first, RoiState second)
{
    if (!available || (first != VISION_EMPTY && first != VISION_OCCUPIED) ||
        (second != VISION_EMPTY && second != VISION_OCCUPIED)) return UNKNOWN_SECTION;
    return static_cast<uint8_t>((first == VISION_OCCUPIED) + (second == VISION_OCCUPIED));
}

const char *roi_state_name(RoiState state)
{
    switch (state) {
    case VISION_EMPTY: return "EMPTY";
    case VISION_OCCUPIED: return "OCCUPIED";
    case VISION_UNKNOWN: return "UNKNOWN";
    default: return "INVALID";
    }
}

void transmission_task(void *)
{
    RoiState last_states[ROI_COUNT];
    bool logged_states = false;
    bool last_available = false;
    uint8_t last_payload[SECTION_COUNT] = {UINT8_MAX, UINT8_MAX, UINT8_MAX};
    TickType_t last_warning = xTaskGetTickCount() - WARNING_INTERVAL;
    bool reported_issue = false;

    bool first = true;
    TickType_t last_classification = 0;
    for (;;) {
        const TickType_t attempt = xTaskGetTickCount();
        service_coordination(esp_timer_get_time());
        if (!first && attempt - last_classification < TX_INTERVAL) {
            vTaskDelay(1);
            continue;
        }
        // Retry an occupied transmit slot on the next tick, using a fresh Vision snapshot.
        if (!radio_work && !espNow.transmitIdle()) { vTaskDelay(1); continue; }
        vision_result_t results[ROI_COUNT];
        bool fresh = false;
        const auto snapshot = vision_try_get_results_with_freshness(results, &fresh);
        if (snapshot == ESP_ERR_TIMEOUT) { vTaskDelay(1); continue; }
        first = false;
        last_classification = attempt;
        const bool snapshot_valid = snapshot == ESP_OK;
        const bool available = snapshot_valid && fresh;
        RoiState states[ROI_COUNT];
        for (size_t i = 0; i < ROI_COUNT; i++) {
            states[i] = snapshot_valid ? roi_state(results[i].state) : VISION_UNKNOWN;
        }
        uint8_t sections[SECTION_COUNT];
        for (size_t i = 0; i < SECTION_COUNT; i++) {
            sections[i] = section_state(available, states[2 * i], states[2 * i + 1]);
        }

        const bool attempted = !radio_work && espNow.send(sections, sizeof(sections), esp_timer_get_time());
        const char *issue = attempted ? nullptr : "ESP-NOW classification send unavailable";
        const bool snapshot_changed = !logged_states || last_available != available ||
                                      std::memcmp(last_states, states, sizeof(states)) != 0;
        if (snapshot_changed) {
            ESP_LOGI(TAG, "ROI states: %s %s %s %s %s %s",
                     roi_state_name(states[0]), roi_state_name(states[1]), roi_state_name(states[2]),
                     roi_state_name(states[3]), roi_state_name(states[4]), roi_state_name(states[5]));
            ESP_LOGI(TAG, "Sections: %u, %u, %u", unsigned(sections[0]), unsigned(sections[1]), unsigned(sections[2]));
            std::memcpy(last_states, states, sizeof(states));
            last_available = available;
            logged_states = true;
        }
        if (attempted && (snapshot_changed || std::memcmp(last_payload, sections, sizeof(sections)) != 0)) {
            ESP_LOGI(TAG, "Payload: %02X %02X %02X", unsigned(sections[0]), unsigned(sections[1]), unsigned(sections[2]));
            std::memcpy(last_payload, sections, sizeof(sections));
        }
        if (issue) {
            if (attempt - last_warning >= WARNING_INTERVAL) {
                ESP_LOGW(TAG, "%s", issue);
                last_warning = attempt;
                reported_issue = true;
            }
        } else if (reported_issue) {
            ESP_LOGI(TAG, "ESP-NOW send requests resumed");
            reported_issue = false;
        }

        vTaskDelay(1);
    }
}

esp_err_t check_radio()
{
    wifi_mode_t mode;
    esp_err_t err = esp_wifi_get_mode(&mode);
    if (err != ESP_OK) return err;
    if (mode != WIFI_MODE_APSTA) {
        ESP_LOGW(TAG, "ESP-NOW requires the running APSTA radio");
        return ESP_ERR_INVALID_STATE;
    }

    wifi_ap_record_t access_point;
    err = esp_wifi_sta_get_ap_info(&access_point);
    // This is the path where SimpleESPNow reuses the driver without starting it or setting its channel.
    if (err != ESP_ERR_WIFI_NOT_CONNECT) {
        ESP_LOGW(TAG, "ESP-NOW requires a started, unassociated station interface");
        return err == ESP_OK ? ESP_ERR_INVALID_STATE : err;
    }

    uint8_t channel;
    wifi_second_chan_t secondary;
    err = esp_wifi_get_channel(&channel, &secondary);
    if (err != ESP_OK) return err;
    ESP_LOGI(TAG, "Wi-Fi channel before ESP-NOW setup %u", unsigned(channel));
    return ESP_OK;
}
}

extern "C" esp_err_t vision_communication_start(void)
{
    esp_err_t err = check_radio();
    if (err != ESP_OK) return err;
    if (!espNow.start(channel::Role::camera, 0)) return ESP_FAIL;
    do { esp_fill_random(&camera_boot, sizeof(camera_boot)); } while (!camera_boot);
    session.start(camera_boot, 0);
    search_at = esp_timer_get_time() + 3000000;
    if (xTaskCreate(transmission_task, "vision_tx", TX_STACK_BYTES, nullptr, 3, nullptr) != pdPASS)
        return ESP_ERR_NO_MEM;
    return ESP_OK;
}

extern "C" void vision_bind_auto_connect(vision_auto_ready_t ready, vision_network_start_t start,
                                           vision_configuration_poll_t poll, vision_network_target_t select,
                                           vision_network_progress_t progress)
{
    portENTER_CRITICAL(&coordination_lock);
    auto_ready = ready;
    auto_start = start;
    auto_poll = poll;
    auto_select = select;
    auto_progress = progress;
    portEXIT_CRITICAL(&coordination_lock);
}

extern "C" bool vision_network_automatic_active(void)
{
    portENTER_CRITICAL(&coordination_lock);
    const bool active = network.automatic;
    portEXIT_CRITICAL(&coordination_lock);
    return active;
}

extern "C" bool vision_configuration_authorized(void)
{
    const auto now = esp_timer_get_time();
    portENTER_CRITICAL(&coordination_lock);
    const bool result = session.authorized(now);
    portEXIT_CRITICAL(&coordination_lock);
    return result;
}

extern "C" uint8_t vision_saved_channel(uint8_t fallback)
{
    return channel::savedChannel(fallback);
}

extern "C" void vision_bind_radio_owner(vision_radio_owner_t request)
{
    portENTER_CRITICAL(&coordination_lock);
    radio_owner = request;
    portEXIT_CRITICAL(&coordination_lock);
}

static bool begin_configuration(vision_configuration_operation_t operation, uint8_t target)
{
    auto now = esp_timer_get_time();
    const auto deadline = now + (target ? 8000000 : 3000000);
    portENTER_CRITICAL(&coordination_lock);
    if (!target || target == radio_channel) {
        target = radio_channel;
    } else {
        operation = VISION_CONFIG_CHANNEL;
    }
    const bool submitted = !network.cookie && !queuedManual.cookie && session.authorized(now) && request_id < UINT32_MAX &&
        transaction.begin(static_cast<channel::Operation>(operation), target, request_id + 1, now);
    if (submitted) ++request_id;
    const uint32_t ownRequest = request_id;
    portEXIT_CRITICAL(&coordination_lock);
    if (!submitted) return false;

    while ((now = esp_timer_get_time()) < deadline) {
        portENTER_CRITICAL(&coordination_lock);
        const bool authorized = session.authorized(now);
        const bool waiting = request_id == ownRequest && transaction.active();
        const bool granted = waiting && authorized && !claimed && transaction.executingAllowed(now);
        if (granted) {
            claimed = true;
            claimed_operation = operation;
        }
        portEXIT_CRITICAL(&coordination_lock);
        if (granted) return true;
        if (!waiting || !authorized) break;
        vTaskDelay(1);
    }
    portENTER_CRITICAL(&coordination_lock);
    if (request_id == ownRequest && !claimed) transaction.abandon(now);
    portEXIT_CRITICAL(&coordination_lock);
    return false;
}

extern "C" bool vision_configuration_begin(vision_configuration_operation_t operation)
{
    return begin_configuration(operation, 0);
}

extern "C" bool vision_network_channel_allowed(uint8_t target)
{
    portENTER_CRITICAL(&coordination_lock);
    const bool allowed = channel::allowed(target, radio_allowed);
    portEXIT_CRITICAL(&coordination_lock);
    return allowed;
}

extern "C" uint8_t vision_network_central_channel(void)
{
    const auto now = esp_timer_get_time();
    portENTER_CRITICAL(&coordination_lock);
    const bool verified = session.synchronized(now) && central_channel == radio_channel &&
                          central_boot == session.peerBoot() && central_generation == session.generation() &&
                          central_channel_at >= 0 && now - central_channel_at < channel::leaseDuration;
    const uint8_t result = verified ? central_channel : 0;
    portEXIT_CRITICAL(&coordination_lock);
    return result;
}

extern "C" bool vision_network_reserve(uint32_t cookie, vision_configuration_operation_t operation,
                                       uint8_t target, vision_network_start_t start,
                                       vision_configuration_poll_t poll, vision_network_progress_t progress,
                                       vision_network_target_t after_scan)
{
    const auto now = esp_timer_get_time();
    portENTER_CRITICAL(&coordination_lock);
    const bool idle = !network.cookie && !claimed && !transaction.active();
    const bool queue = network.automatic && !queuedManual.cookie;
    const bool available = cookie && cookie != automaticCookie && !queuedManual.cookie && (idle || queue) &&
                           session.authorized(now) && (!target || channel::allowed(target, radio_allowed));
    if (available) {
        auto& work = queue ? queuedManual : network;
        work.cookie = cookie;
        work.grant_boot = session.peerBoot();
        work.grant_generation = session.generation();
        work.operation = operation;
        work.target = target;
        work.start = start;
        work.poll = poll;
        work.progress = progress;
        work.after_scan = after_scan;
        work.deadline = now + (queue ? queuedManualTimeout : handoff_timeout);
    }
    portEXIT_CRITICAL(&coordination_lock);
    return available;
}

extern "C" void vision_network_release(uint32_t cookie, bool execute)
{
    portENTER_CRITICAL(&coordination_lock);
    auto& work = queuedManual.cookie == cookie ? queuedManual : network;
    if (cookie && cookie != automaticCookie && work.cookie == cookie && !work.released && !work.handoff_failed) {
        work.released = execute;
        work.handoff_failed = !execute;
    }
    portEXIT_CRITICAL(&coordination_lock);
}

extern "C" bool vision_configuration_execution(vision_configuration_operation_t operation)
{
    const auto now = esp_timer_get_time();
    portENTER_CRITICAL(&coordination_lock);
    const bool expected = operation == claimed_operation ||
        (operation == VISION_CONFIG_CONNECT && claimed_operation == VISION_CONFIG_CHANNEL);
    const bool allowed = claimed && expected && !network.revoked && transactionAuthorized(now) &&
                         transaction.executingAllowed(now);
    portEXIT_CRITICAL(&coordination_lock);
    return allowed;
}

extern "C" void vision_configuration_follow(vision_configuration_poll_t poll)
{
    portENTER_CRITICAL(&coordination_lock);
    if (claimed) poll_work = poll;
    portEXIT_CRITICAL(&coordination_lock);
}

extern "C" void vision_configuration_finish(bool success)
{
    const auto now = esp_timer_get_time();
    portENTER_CRITICAL(&coordination_lock);
    if (claimed) transaction.finish(success, now);
    claimed = false;
    poll_work = nullptr;
    portEXIT_CRITICAL(&coordination_lock);
}
