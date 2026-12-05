#pragma once

#include <cstdint>

namespace SimpleWifi
{
// Owns and starts the STA radio. Call setup, connect and update from one task.
bool setup();
bool connect(const char* ssid, const char* password);
void update();
bool associated();
bool hasIp();
uint8_t channel(); // Zero before setup or if the channel query fails.
}
