#pragma once
#include "Automatic.h"
#include "process/manual/Manual.h"
#include "system/ColorData.h"
#include "ChannelRadio.h"

// Live installation evidence. The currently installed Ladder has no agreed run/abort
// permission or path-clear acknowledgement. Missing evidence inhibits physical operation.
struct AutomaticSite {
    bool runPermission = false, reconciled = false, prefeedClear = false;
    int64_t dischargeClearUs = -1; // optional, independent ramp-clear evidence
    bool destinationArrivalProvesClear = false; // verified unobstructed gravity path
};

struct AutomaticLimits {
    unsigned revision = AUTOMATIC_PLC_CONTRACT_REVISION;
    unsigned handshakeMs = AUTOMATIC_HANDSHAKE_MS, feedMs = AUTOMATIC_FEED_MAX_MS, homeMs = AUTOMATIC_HOME_MAX_MS;
    int routeMs = AUTOMATIC_ROUTE_SETTLE_MS;
};

class AutomaticHardware {
public:
    AutomaticHardware(Automatic& seq, Manual& instrument, channel::Radio& radio, SimpleNEMA& x, SimpleNEMA& y,
                      AutomaticLimits limits = {})
        : limits_(limits), seq_(seq), instrument_(instrument), radio_(radio), x_(x), y_(y) {}
    Automatic::Inputs inputs(int64_t now, uint32_t bt, const ColorData&, const uint8_t (&sections)[3],
                             int64_t visionUs, const AutomaticSite&, bool permitted) const;
    void event(extension::Input, int64_t at, uint32_t cause, int64_t now, uint32_t id = 0);
    void service(Automatic::Inputs, uint32_t bt);
    void reset();
    bool waterSound(int64_t now, uint32_t& elapsedMs) const;
private:
    using Op = Automatic::Op;
    using Command = Automatic::Command;
    const AutomaticLimits limits_;
    Automatic& seq_;
    Manual& instrument_;
    channel::Radio& radio_;
    SimpleNEMA& x_;
    SimpleNEMA& y_;
    Command io_{}, deferredIo_{}, motion_{}, procedure_{};
    uint32_t bt_ = 0, ticket_ = 0, open_ = 0, close_ = 0;
    int64_t sent_ = 0, lease_ = 0, end_ = 0, rise_ = -1, pumpHigh_ = -1;
    int64_t routeApplied_ = -1, contactAt_ = -1;
    bool ack_ = false, armedIo_ = false, seenRise_ = false;
    int mirror_ = -1;
    bool mirrorHigh_ = false;
    uint32_t ioGeneration_ = 0;
    extension::Classification heldRoute_{};
    bool startIo(const Automatic::Inputs&);
    void serviceIo(const Automatic::Inputs&);
    void start(Command, const Automatic::Inputs&);
    void motion(const Automatic::Inputs&);
};
