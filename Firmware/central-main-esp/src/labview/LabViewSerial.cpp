#include "labview/LabViewSerial.h"
#include "ExtensionConsole.h"
#include "SimpleUART.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <atomic>
#include <cstdio>

namespace labview {
namespace {
SimpleUART usb(UART_NUM_0, SimpleUART::Attachment::ExistingDriver);
Framer decoder;
std::atomic<bool> quiet{};
std::atomic<unsigned> writers{};
std::atomic<vprintf_like_t> original{std::vprintf};
bool selected{}, draining{}, entering{};
size_t emptyTxSpace{};
char block[128];
unsigned cursor{}, count{};
int64_t firstByteAt{}, lastEmptyAt{}, blockAt{}, acceptedAt{};
constexpr int64_t partialTimeoutUs = 250000; // Existing NEMA motion lease.

int consolePrint(const char* format, va_list args)
{
    ++writers;
    const int n = quiet.load() ? 0 : original.load()(format, args);
    --writers;
    return n;
}

bool idle()
{
    // IDF 5.5 checks the hardware FIFO in uart_wait_tx_done. An idle FIFO alone
    // can precede the next ISR transfer from the TX ring.
    size_t free=0;
    return !writers.load() && uart_get_tx_buffer_free_size(UART_NUM_0,&free)==ESP_OK &&
           free==emptyTxSpace && uart_wait_tx_done(UART_NUM_0,0)==ESP_OK;
}
}

void setupConsole()
{
    original = esp_log_set_vprintf(consolePrint);
}

void serviceConsole()
{
    if (draining && idle()) {
        draining = false;
        quiet = false;
    }
}

void discard()
{
    cursor=count=0;
    firstByteAt=0;
    lastEmptyAt=esp_timer_get_time();
    decoder.clear();
    if (selected) uart_flush_input(UART_NUM_0);
}

bool open()
{
    if (selected) return true;
    quiet = true;
    if (!channel::selectUsbData(true)) {
        quiet = draining;
        return false;
    }
    // Before the first LabVIEW response the driver ring is empty: the ordinary
    // diagnostic sink writes through the boot console.
    if (!emptyTxSpace && (uart_get_tx_buffer_free_size(UART_NUM_0,&emptyTxSpace)!=ESP_OK || !emptyTxSpace)) {
        channel::selectUsbData(false);
        quiet=draining;
        return false;
    }
    selected=true;
    draining=false;
    entering=true;
    discard();
    return true;
}

void close(const char* reason)
{
    if (!selected) return;
    discard();
    channel::selectUsbData(false,reason);
    selected=false;
    draining=true; // Finish the last complete CSV before restoring diagnostic text.
}

int64_t receivedAtUs() { return acceptedAt; }

Rx receive(Input& request)
{
    if (!selected) return Rx::None;
    if (entering) {
        if (!idle()) return Rx::None;
        entering=false;
    }
    if (!channel::usbReceiveHealthy()) { discard(); return Rx::Fault; }
    const int64_t now=esp_timer_get_time();
    if (firstByteAt && now-firstByteAt >= partialTimeoutUs) { discard(); return Rx::Fault; }
    if (cursor==count) {
        const int n=usb.readNow(block,sizeof(block));
        if (n<0 || !channel::usbReceiveHealthy()) { discard(); return Rx::Fault; }
        // Bytes already queued cannot gain a new lease merely by being processed later.
        // When readNow returns less than requested the RX ring has been emptied.
        blockAt=lastEmptyAt;
        if (n<int(sizeof(block))) lastEmptyAt=now;
        if (n && now-blockAt>=partialTimeoutUs) { discard(); return Rx::Fault; }
        cursor=0;
        count=static_cast<unsigned>(n);
    }
    while (cursor<count) {
        if (!firstByteAt) firstByteAt=blockAt;
        if (now-firstByteAt>=partialTimeoutUs) { discard(); return Rx::Fault; }
        const Rx result=decoder.feed(block[cursor++],request);
        if (result!=Rx::None) {
            acceptedAt=firstByteAt;
            firstByteAt=0;
            return result;
        }
    }
    return Rx::None;
}

bool reply(const Output& snapshot)
{
    if (!selected || entering) return false;
    char frame[outputCapacity];
    const auto n=format(snapshot,frame,sizeof(frame));
    return n && usb.tryWrite(frame,n);
}
}
