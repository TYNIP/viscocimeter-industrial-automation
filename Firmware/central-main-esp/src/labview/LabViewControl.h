#pragma once
#include <cstdint>
#include "LabViewProtocol.h"
#include "process/automatic/Automatic.h"

class Manual;
class LiveData;
struct ColorData;
namespace channel { class Radio; }

namespace labview {
bool begin();
void end(const char* reason=nullptr);
const char* status();
bool ownsInstrument();
bool ownsExtension();
// A non-null result requests the existing coordinated STOP, including checked remote shutdown.
const char* update(Manual& instrument, channel::Radio& io, LiveData& live, const ColorData& color,
                   const uint8_t (&sections)[3], bool visionFresh, uint32_t btSession, int64_t now,
                   Automatic& automatic, const Automatic::Inputs& machine);
}
