#pragma once
#include "labview/LabViewProtocol.h"
#include <cstdint>

namespace labview {
void setupConsole();
void serviceConsole();
bool open();
void close(const char* reason=nullptr);
void discard();
Rx receive(Input& request);
int64_t receivedAtUs();
bool reply(const Output& snapshot);
}
