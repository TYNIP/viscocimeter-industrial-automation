#pragma once

#include "ChannelSession.h"

namespace extension { enum class Classification : uint8_t; enum class Input : uint8_t; enum class Output : uint8_t; }

namespace channel {
struct Packet {
    int64_t received;
    uint8_t data[wireSize];
    uint8_t source[6];
    uint8_t size;
};
struct ExtensionPacket {
    int64_t received;
    char data[112];
    uint8_t size;
};
enum class ExtensionResult : uint8_t { Ok, Unsupported, Timeout, LinkLost, Denied, GpioError, Unconfigured };
struct ExtensionClassification { extension::Classification value{}; int64_t receivedAt{-1}; };
struct ExtensionState { bool valid{}, high{}; int64_t receivedAt{-1}; uint32_t cause{}; };

uint8_t savedChannel(uint8_t fallback);
bool saveChannel(uint8_t channel);

class Radio {
public:
    bool start(Role role, uint8_t channel);
    bool control(Packet& frame);
    bool classification(Packet& frame);
    bool overflowed();
    bool send(const uint8_t* data, size_t size, int64_t now);
    void service(int64_t now);
    uint8_t current() const;
    uint16_t allowedChannels() const;
    bool transmitIdle() const;
    bool takeFailedHeartbeat();
    bool changeCentralChannel(uint8_t channel);

    void startExtension(const uint8_t (&mac)[6], void (*emergencyStop)() = nullptr,
                        bool (*commandsAllowed)() = nullptr, bool (*automaticAllowed)() = nullptr);
    void updateExtension(bool retuning);
    bool extensionConnected() const;
    ExtensionState extensionStopped() const;
    uint32_t extensionGeneration() const;
    uint32_t commandExtension(const char* name);
    bool readExtensionResult(uint32_t& id, ExtensionResult& result);
    uint32_t setExtensionOutput(extension::Output signal, bool high);
    uint32_t setExtensionRequest(extension::Output signal, bool pressed, int64_t evidenceAt);
    bool renewExtensionRequest(extension::Output signal, int64_t evidenceAt);
    uint32_t selectClassification(extension::Classification target);
    uint32_t automaticFeed(bool left, bool initial, uint32_t maxHoldMs);
    uint32_t closeAutomaticFeed();
    uint32_t automaticDone(bool high);
    uint32_t startAutomaticPump();
    ExtensionClassification extensionClassification() const;
    uint32_t startExtensionPump();
    uint32_t stopExtensionPump();
    uint32_t stopExtension();
    uint32_t clearExtensionStop();
    ExtensionState getExtensionInput(extension::Input signal) const;
    ExtensionState getExtensionOutput(extension::Output signal) const;
    bool readExtensionEvent(extension::Input& input, int64_t* receivedAt = nullptr, uint32_t* cause = nullptr,
                            uint32_t* id = nullptr);
    bool extensionEmergencyLatched() const;
    bool extensionResumeSeen() const;
    uint32_t armAfterEmergency();
    bool finishEmergencyRecovery();

private:
    bool addExtensionPeer(const uint8_t (&mac)[6], const uint8_t* lmk);
    bool extensionOverflowed();
    void flushExtension();
    bool readExtension(ExtensionPacket& packet);
    bool sendExtension(const char* data, size_t size, int64_t now);
};
}
