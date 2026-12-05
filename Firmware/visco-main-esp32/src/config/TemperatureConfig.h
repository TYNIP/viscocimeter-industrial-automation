#pragma once
#include <cstdint>

namespace thermal {
constexpr int gpio = 32;
constexpr unsigned origin = 1;   // Single probe on the instrument. No spindle mapping is known.
constexpr unsigned resolution = 12;
constexpr uint8_t configuration = 0x1f | ((resolution - 9) << 5);
constexpr uint32_t conversionMs = 750;  // DS18B20 maximum at 12 bits.
constexpr uint32_t readAfterMs = 800;   // Dani's nonblocking settling interval.
constexpr uint32_t busyTimeoutMs = 1000; // Busy after the settling interval is polled until this deadline.
constexpr uint32_t intervalMs = 1000;   // Conversion plus bounded bus service at 10 ms per tick.
constexpr uint32_t staleMs = 2 * intervalMs;
}
