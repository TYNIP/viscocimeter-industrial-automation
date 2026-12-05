#pragma once
#include <cstdint>

// Electrical boundary for the single externally powered DS18B20.
namespace oneWire {
bool setup();
enum class Presence { Present, Absent, BusLow };
Presence reset();
bool readBit();
uint8_t readByte();
void writeByte(uint8_t value);
}
