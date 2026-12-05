#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Initialize ESP-NOW on the running APSTA radio and start sending if a peer is configured.
esp_err_t vision_communication_start(void);
bool vision_configuration_authorized(void);
typedef enum {
    VISION_CONFIG_SCAN = 1,
    VISION_CONFIG_CONNECT = 2,
    VISION_CONFIG_CHANNEL = 3,
    VISION_CONFIG_DISCONNECT = 4,
    VISION_CONFIG_MUTATION = 5
} vision_configuration_operation_t;
typedef bool (*vision_configuration_poll_t)(bool permitted, bool *success);

enum { VISION_RADIO_WAIT, VISION_RADIO_READY, VISION_RADIO_FAILED };
typedef int (*vision_radio_owner_t)(uint8_t channel, bool commit);
uint8_t vision_saved_channel(uint8_t fallback);
void vision_bind_radio_owner(vision_radio_owner_t request);
typedef bool (*vision_auto_ready_t)(void);
bool vision_configuration_begin(vision_configuration_operation_t operation);
typedef enum {
    VISION_NETWORK_QUEUED, VISION_NETWORK_AUTHORIZING, VISION_NETWORK_PREPARING,
    VISION_NETWORK_SWITCHING, VISION_NETWORK_SYNCHRONIZING, VISION_NETWORK_EXECUTING,
    VISION_NETWORK_FINALIZING, VISION_NETWORK_RECOVERING, VISION_NETWORK_COMPLETE,
    VISION_NETWORK_FAILED, VISION_NETWORK_CANCELLED, VISION_NETWORK_COORDINATION_FAILED,
    VISION_NETWORK_HANDOFF_FAILED, VISION_NETWORK_ADMISSION_TIMEOUT
} vision_network_stage_t;
typedef esp_err_t (*vision_network_start_t)(uint32_t cookie);
typedef uint8_t (*vision_network_target_t)(uint32_t cookie);
typedef void (*vision_network_progress_t)(uint32_t cookie, vision_network_stage_t stage);

void vision_bind_auto_connect(vision_auto_ready_t ready, vision_network_start_t start,
                              vision_configuration_poll_t poll, vision_network_target_t select,
                              vision_network_progress_t progress);
bool vision_network_automatic_active(void);

bool vision_network_channel_allowed(uint8_t channel);
uint8_t vision_network_central_channel(void);
bool vision_network_reserve(uint32_t cookie, vision_configuration_operation_t operation, uint8_t target,
                            vision_network_start_t start, vision_configuration_poll_t poll,
                            vision_network_progress_t progress, vision_network_target_t after_scan);
void vision_network_release(uint32_t cookie, bool execute);
bool vision_configuration_execution(vision_configuration_operation_t operation);
void vision_configuration_follow(vision_configuration_poll_t poll);
void vision_configuration_finish(bool success);

#ifdef __cplusplus
}
#endif
