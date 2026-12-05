#pragma once

#include <cstddef>
#include <cstdint>

namespace channel {
constexpr size_t wireSize = 36;
constexpr uint8_t centralMac[] = {0x8c, 0x94, 0xdf, 0x92, 0xf4, 0xf8};
constexpr uint8_t cameraMac[] = {0x28, 0x84, 0x85, 0x5a, 0xd5, 0xe0};

enum class Role { central, camera };
enum class Type : uint8_t {
    hello = 1, status, request, prepare, ready, commit, confirm, abort
};
enum class Operation : uint16_t {
    scan = 1, connect, channelChange, disconnect, configuration
};
constexpr uint16_t bootstrap = 0x8000;
constexpr uint16_t permitted = 0x01;
constexpr uint16_t quiescent = 0x02;
constexpr uint16_t fenced = 0x04;
constexpr uint16_t automaticPermission = 0x08;
constexpr uint16_t operationMask = 0x0f;
constexpr uint16_t automaticTransaction = 0x80;
constexpr uint16_t resultMask = 0x30;
constexpr uint16_t arrived = 0x10;
constexpr uint16_t success = 0x20;
constexpr uint16_t failed = 0x30;

struct Message {
    Type type{};
    uint32_t session{};
    uint32_t transaction{};
    uint8_t current{};
    uint8_t target{};
    uint16_t detail{};
    uint64_t sender{};
    uint64_t receiver{};
    uint32_t sequence{};
};

bool allowed(uint8_t channel, uint16_t mask);
bool encode(uint8_t (&wire)[wireSize], const Message& message, Role sender, uint16_t mask);
bool decode(Message& message, const uint8_t* wire, size_t size, const uint8_t* source,
            Role sender, uint16_t mask);
}
