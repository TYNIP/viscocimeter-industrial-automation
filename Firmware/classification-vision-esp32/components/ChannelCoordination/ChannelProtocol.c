#include "ChannelProtocol.h"

#include <string.h>

static const uint8_t magic[] = {0x56, 0x43};

bool channel_is_allowed(uint8_t channel, uint16_t allowed_channels)
{
    return channel >= 1 && channel <= 14 && (allowed_channels & (1u << channel));
}

static bool valid_message(const channel_message_t *message, channel_role_t sender, uint16_t allowed_channels)
{
    if (sender != CHANNEL_COORDINATOR && sender != CHANNEL_CAMERA && sender != CHANNEL_FOLLOWER) return false;
    if (!channel_is_allowed(message->current, allowed_channels)) return false;
    if (message->type == CHANNEL_HELLO || message->type == CHANNEL_STATUS) {
        if (message->transaction || message->target || message->detail) return false;
        if (message->type == CHANNEL_HELLO) return sender != CHANNEL_COORDINATOR && message->session == 0;
        return sender == CHANNEL_COORDINATOR && message->session != 0;
    }
    if (!message->session || message->target == message->current ||
        !channel_is_allowed(message->target, allowed_channels)) return false;
    if (message->type == CHANNEL_REQUEST) {
        return sender == CHANNEL_CAMERA && !message->transaction && !message->detail;
    }
    if (!message->transaction) return false;
    switch (message->type) {
    case CHANNEL_PREPARE:
    case CHANNEL_COMMIT:
    case CHANNEL_ABORT:
        return sender == CHANNEL_COORDINATOR && !message->detail;
    case CHANNEL_READY:
        return sender != CHANNEL_COORDINATOR && !message->detail;
    case CHANNEL_CONFIRM:
        return sender != CHANNEL_COORDINATOR && message->detail >= CHANNEL_RADIO_CONFIRMED &&
               message->detail <= CHANNEL_STA_UNAVAILABLE;
    default:
        return false;
    }
}

static uint32_t read_u32(const uint8_t *bytes)
{
    return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8) |
           ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
}

static void write_u32(uint8_t *bytes, uint32_t value)
{
    for (unsigned i = 0; i < 4; i++) bytes[i] = (uint8_t)(value >> (8 * i));
}

bool channel_encode(uint8_t wire[CHANNEL_CONTROL_SIZE], const channel_message_t *message,
                    channel_role_t sender, uint16_t allowed_channels)
{
    if (!wire || !message || !valid_message(message, sender, allowed_channels)) return false;
    memcpy(wire, magic, sizeof(magic));
    wire[2] = CHANNEL_CONTROL_VERSION;
    wire[3] = (uint8_t)message->type;
    write_u32(wire + 4, message->session);
    write_u32(wire + 8, message->transaction);
    wire[12] = message->current;
    wire[13] = message->target;
    wire[14] = message->detail;
    wire[15] = 0;
    return true;
}

bool channel_decode(channel_message_t *message, const uint8_t *wire, size_t size,
                    const uint8_t source[CHANNEL_STA_MAC_SIZE], const channel_peer_t *expected,
                    uint16_t allowed_channels)
{
    const uint8_t unspecified[CHANNEL_STA_MAC_SIZE] = {0};
    if (!message || !wire || size != CHANNEL_CONTROL_SIZE || !source || !expected ||
        (source[0] & 1u) || !memcmp(source, unspecified, sizeof(unspecified)) ||
        memcmp(source, expected->sta_mac, CHANNEL_STA_MAC_SIZE) || memcmp(wire, magic, sizeof(magic)) ||
        wire[2] != CHANNEL_CONTROL_VERSION || wire[15] != 0) return false;

    channel_message_t candidate = {
        .type = (channel_message_type_t)wire[3],
        .session = read_u32(wire + 4),
        .transaction = read_u32(wire + 8),
        .current = wire[12],
        .target = wire[13],
        .detail = wire[14]
    };
    if (!valid_message(&candidate, expected->role, allowed_channels)) return false;
    *message = candidate;
    return true;
}

bool channel_matches_phase(const channel_message_t *message, const channel_message_t *active,
                           channel_message_type_t expected_type)
{
    return message && active && active->session && active->transaction &&
           message->type == expected_type && message->session == active->session &&
           message->transaction == active->transaction && message->current == active->current &&
           message->target == active->target;
}

bool channel_transaction_is_newer(uint32_t candidate, uint32_t previous)
{
    uint32_t distance = candidate - previous;
    return candidate && (!previous || (distance && distance < UINT32_C(0x80000000)));
}
