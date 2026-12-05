#pragma once

#include <cstdint>
#include <cstring>

namespace extension {
enum class Input : uint8_t {
    RightEmpty, LeftEmpty, NemaNext, EmergencyStop, EmergencyResume, ResetInitial, Count
};
enum class Output : uint8_t {
    RightRequest, LeftRequest, InitialReady, Fan, Pump, MeasurementDone,
    StorageHighFull, StorageMediumFull, StorageWasteFull, Count
};
inline constexpr const char* inputNames[] = {
    "RIGHT_EMPTY", "LEFT_EMPTY", "NEMA_NEXT", "EMERGENCY_STOP", "EMERGENCY_RESUME", "RESET_INITIAL"
};
inline constexpr const char* outputNames[] = {
    "RIGHT_REQUEST", "LEFT_REQUEST", "INITIAL_READY", "FAN", "PUMP",
    "MEASUREMENT_DONE", "STORAGE_HIGH_FULL", "STORAGE_MEDIUM_FULL", "STORAGE_WASTE_FULL"
};
inline constexpr unsigned inputCount = unsigned(Input::Count);
inline constexpr unsigned outputCount = unsigned(Output::Count);

static_assert(inputCount == 6 && outputCount == 9);

enum class AutoCommand : uint8_t { PrimeLeft, PrimeRight, FeedLeft, FeedRight, FeedOff, DoneOn, DoneOff, Pump, Count };
inline constexpr const char* autoNames[] = {
    "AUTO_PRIME_L", "AUTO_PRIME_R", "AUTO_FEED_L", "AUTO_FEED_R", "AUTO_FEED_OFF", "AUTO_DONE_ON", "AUTO_DONE_OFF", "AUTO_PUMP"
};
inline AutoCommand autoCommand(const char* name)
{
    for (unsigned i = 0; i < unsigned(AutoCommand::Count); ++i)
        if (name && !std::strcmp(name, autoNames[i])) return AutoCommand(i);
    return AutoCommand::Count;
}
inline bool startsFeed(AutoCommand cmd) { return cmd <= AutoCommand::FeedRight; }

enum class Classification : uint8_t { None, High, Low, Waste, Unknown };
inline constexpr const char* classificationNames[] = {"CLASS_NONE", "CLASS_HIGH", "CLASS_LOW", "CLASS_WASTE", "CLASS_UNKNOWN"};
inline const char* classificationName(Classification value)
{
    const auto i = unsigned(value);
    return i <= unsigned(Classification::Unknown) ? classificationNames[i] : classificationNames[4];
}
inline bool parseClassification(const char* name, Classification& value)
{
    for (unsigned i = 0; i <= unsigned(Classification::Unknown); ++i) {
        if (name && !std::strcmp(name, classificationNames[i])) {
            value = Classification(i);
            return true;
        }
    }
    return false;
}
static_assert(sizeof(inputNames) / sizeof(*inputNames) == inputCount);
static_assert(sizeof(outputNames) / sizeof(*outputNames) == outputCount);

inline bool parseOutputCommand(const char* name, Output& output, bool& high)
{
    for (unsigned i = 0; i < outputCount; ++i) {
        const std::size_t size = std::strlen(outputNames[i]);
        if (i == unsigned(Output::Pump) || std::strncmp(name, outputNames[i], size)) continue;
        high = !std::strcmp(name + size, "_ON");
        if (!high && std::strcmp(name + size, "_OFF")) continue;
        output = Output(i);
        return true;
    }
    return false;
}
}
