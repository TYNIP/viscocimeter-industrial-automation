#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { CHANNEL_CONTROL_SIZE = 16, CHANNEL_CONTROL_VERSION = 1, CHANNEL_STA_MAC_SIZE = 6 };

typedef enum {
    CHANNEL_HELLO = 1,
    CHANNEL_STATUS = 2,
    CHANNEL_REQUEST = 3,
    CHANNEL_PREPARE = 4,
    CHANNEL_READY = 5,
    CHANNEL_COMMIT = 6,
    CHANNEL_CONFIRM = 7,
    CHANNEL_ABORT = 8
} channel_message_type_t;

typedef enum {
    CHANNEL_COORDINATOR, CHANNEL_CAMERA, CHANNEL_FOLLOWER
} channel_role_t;

typedef enum {
    CHANNEL_RADIO_CONFIRMED = 1,
    CHANNEL_STA_READY = 2,
    CHANNEL_STA_UNAVAILABLE = 3
} channel_confirmation_t;

typedef struct {
    uint32_t session;
    uint32_t transaction;
    channel_message_type_t type;
    uint8_t current;
    uint8_t target;
    uint8_t detail;
} channel_message_t;

typedef struct {
    uint8_t sta_mac[CHANNEL_STA_MAC_SIZE];
    channel_role_t role;
} channel_peer_t;

// Bit n permits channel n. The caller supplies its radio and regulatory mask.
bool channel_is_allowed(uint8_t channel, uint16_t allowed_channels);
bool channel_encode(uint8_t wire[CHANNEL_CONTROL_SIZE], const channel_message_t *message,
                    channel_role_t sender, uint16_t allowed_channels);
// source is the ESP-NOW receive metadata. Matching a MAC does not authenticate a frame.
bool channel_decode(channel_message_t *message, const uint8_t *wire, size_t size,
                    const uint8_t source[CHANNEL_STA_MAC_SIZE], const channel_peer_t *expected,
                    uint16_t allowed_channels);
bool channel_matches_phase(const channel_message_t *message, const channel_message_t *active,
                           channel_message_type_t expected_type);
// Compare transaction IDs only within one coordinator session. ID zero is reserved.
bool channel_transaction_is_newer(uint32_t candidate, uint32_t previous);

#ifdef __cplusplus
}
#endif
