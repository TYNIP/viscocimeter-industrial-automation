#include "ChannelProtocolV2.h"

#include <cstring>

namespace channel {
namespace {
constexpr uint8_t magic[] = {0x56, 0x43};
constexpr uint8_t version = 2;

uint64_t read(const uint8_t* bytes, unsigned count)
{
    uint64_t value = 0;
    for (unsigned i = 0; i < count; ++i) value |= uint64_t(bytes[i]) << (8 * i);
    return value;
}

void write(uint8_t* bytes, unsigned count, uint64_t value)
{
    for (unsigned i = 0; i < count; ++i) bytes[i] = uint8_t(value >> (8 * i));
}

bool valid(const Message& m, Role sender, uint16_t mask)
{
    if (sender != Role::central && sender != Role::camera) return false;
    if (!allowed(m.current, mask) || !m.sender || !m.sequence) return false;
    if (m.type == Type::hello) {
        if (m.target || m.detail) return false;
        if (sender == Role::central) return m.session && bool(m.receiver) == bool(m.transaction);
        return !m.session && m.receiver && m.transaction;
    }
    if (!m.session || !m.receiver) return false;
    if (m.type == Type::confirm && m.detail == bootstrap)
        return sender == Role::camera && m.transaction && !m.target;
    if (m.type == Type::status) {
        if (m.target) return false;
        if (sender == Role::camera) return m.detail == 0 || m.detail == quiescent;
        return (!m.transaction && !(m.detail & ~(permitted | automaticPermission))) ||
               (m.transaction && m.detail == fenced);
    }
    if (!m.transaction || !allowed(m.target, mask)) return false;
    const unsigned operation = m.detail & operationMask;
    if (operation < unsigned(Operation::scan) || operation > unsigned(Operation::configuration))
        return false;
    if (m.detail & ~(operationMask | automaticTransaction | resultMask)) return false;
    if ((m.detail & automaticTransaction) && operation > unsigned(Operation::channelChange)) return false;
    const unsigned result = m.detail & resultMask;
    switch (m.type) {
    case Type::request:
    case Type::ready:
        return sender == Role::camera && result == 0;
    case Type::prepare:
    case Type::commit:
    case Type::abort:
        return sender == Role::central && result == 0;
    case Type::confirm:
        return result == arrived || result == success || result == failed;
    default:
        return false;
    }
}
}

bool allowed(uint8_t channel, uint16_t mask)
{
    return channel >= 1 && channel <= 14 && (mask & (1u << channel));
}

bool encode(uint8_t (&wire)[wireSize], const Message& m, Role sender, uint16_t mask)
{
    if (!valid(m, sender, mask)) return false;
    std::memcpy(wire, magic, sizeof(magic));
    wire[2] = version;
    wire[3] = uint8_t(m.type);
    write(wire + 4, 4, m.session);
    write(wire + 8, 4, m.transaction);
    wire[12] = m.current;
    wire[13] = m.target;
    write(wire + 14, 2, m.detail);
    write(wire + 16, 8, m.sender);
    write(wire + 24, 8, m.receiver);
    write(wire + 32, 4, m.sequence);
    return true;
}

bool decode(Message& message, const uint8_t* wire, size_t size, const uint8_t* source,
            Role sender, uint16_t mask)
{
    const uint8_t* expected = sender == Role::central ? centralMac : cameraMac;
    if (!wire || !source || size != wireSize || std::memcmp(source, expected, sizeof(centralMac)) ||
        std::memcmp(wire, magic, sizeof(magic)) || wire[2] != version) return false;

    const Message candidate{Type(wire[3]), uint32_t(read(wire + 4, 4)), uint32_t(read(wire + 8, 4)),
                            wire[12], wire[13], uint16_t(read(wire + 14, 2)),
                            read(wire + 16, 8), read(wire + 24, 8), uint32_t(read(wire + 32, 4))};
    if (!valid(candidate, sender, mask)) return false;
    message = candidate;
    return true;
}
}
