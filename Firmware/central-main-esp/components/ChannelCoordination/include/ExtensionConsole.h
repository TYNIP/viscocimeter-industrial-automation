#pragma once

namespace channel {
// The IoT diagnostic console and the NI-VISA reader share the existing UART0 driver.
bool selectUsbData(bool selected, const char* stopReason=nullptr);
bool usbReceiveHealthy();
}
