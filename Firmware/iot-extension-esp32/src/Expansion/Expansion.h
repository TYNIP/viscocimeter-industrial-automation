#pragma once

#include "IoT/ExtensionLink.h"
#include "IoT/ExtensionSignals.h"

namespace Expansion {
void setup();
void update();
bool stop();
bool outputsStopped();
void snapshot();
int input(extension::Input signal); // -1 means not qualified or unavailable.
int output(extension::Output signal); // GPIO pad level, or -1 if unavailable.
extension::ResultCode request(bool left, bool renewal, int64_t expiresAt);
extension::ResultCode command(const char* name);
extension::ResultCode automatic(extension::AutoCommand command, uint32_t id, uint32_t maxHoldMs);
bool report(extension::Kind& kind, const char*& name, bool& high, bool priorityOnly = false,
            int64_t* expiresAt = nullptr, uint32_t* cause = nullptr);
}
