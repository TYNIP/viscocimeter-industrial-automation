#pragma once

#include <cmath>
#include <cstdint>

class Automatic {
public:
    enum class Owner { None, Nextion, LabView };
    enum class Strategy { OneCycle, Interlock };
    enum class Side { Left, Right };
    enum class Color { Unknown, Red, Blue };
    enum class Route { None, High, Low, Waste };
    enum class Op { None, HomeY, RaiseY, LowerY, FanOn, FanOff, FeedLeft, FeedRight,
        FeedOff, DoneOn, DoneOff, Index, Arm, Air, Liquid, Measure, Pump, RouteHigh, RouteLow, RouteWaste };
    enum class Phase { Idle, Prepare, Home, Raise, Feed, FirstGrant, Index, FeedClose,
        DoneClose, Transfer, Arm, Air, Lower, Liquid, Measure, Decide, Dose,
        Storage, RouteSet, SignalDone, FinalGrant, Discharge, Fault };

    struct Inputs {
        int64_t nowUs = 0;
        uint32_t generation = 0;
        // Commissioning evidence supplied by the installation. Physical release requires the agreed PLC contract.
        bool compatible = false, reconciled = false, healthy = false;
        bool searchAllowed = false, prefeedAllowed = false;
        int64_t plcTimeoutUs = 0; // verified allowance for grant/closure, independent of the 400 ms delivery lifetime
        bool referenced = false, yTop = false, yBottom = false, motorsOff = false;
        bool xMoving = false, yMoving = false, fan = false, done = false, side[2] = {};
        int empty[2] = {-1,-1}; // left, right; 0 available, 1 empty, -1 unknown
        int64_t nextAtUs = -1, nextRiseUs = -1; // fresh physical level report; distinct one-shot event for this update only
        bool nextHigh = false, closureProven = false; // LOW correlated to this transfer's closing output command
        bool procedureActive = false; // existing effective acquisition evidence for the selected spindle
        Color color = Color::Unknown;
        int64_t colorAtUs = -1; // fresh independently acquired RGB windows at M only
        int storage[3] = {3,3,3}; // WASTE, LOW, HIGH; 3 = stale/unknown
        int64_t storageAtUs = -1;
        bool dischargeClear = false;
        int64_t clearAtUs = -1; // new path-clear evidence for this passage, never cached from an earlier can
    };
    struct Command { Op op = Op::None; uint32_t id = 0; unsigned spindle = 0; };
    struct Request { uint32_t id = 0; Side side = Side::Left; bool reserved = false; };
    struct Can {
        uint32_t id = 0; Side side = Side::Left; unsigned spindle = 0;
        Color color = Color::Unknown; double mean = NAN; bool corrected = false; Route route = Route::None;
    };

    bool begin(Owner, const Inputs&);
    bool setStrategy(Strategy);
    bool enqueue(Side);
    bool replace(unsigned zeroBased, Side);
    bool usbFrame(bool manual, bool automatic, const int (&cycle)[4]);
    Command update(const Inputs&);
    void complete(uint32_t id, bool ok, double mean = NAN);
    void stop(const char* staticReason);
    bool faulted() const { return phase_ == Phase::Fault; }
    bool busy() const { return owner_ != Owner::None && (phase_ != Phase::Idle || count_ != 0); }
    Owner owner() const { return owner_; }
    Strategy strategy() const { return strategy_; }
    Phase phase() const { return phase_; }
    unsigned count() const { return count_; }
    const Request* slot(unsigned i) const { return i < count_ ? &queue_[i] : nullptr; }
    const Can& feeding() const { return f_; }
    const Can& measuring() const { return m_; }
    const Can& discharging() const { return d_; }
    bool uncertain() const { return uncertain_; }
    const char* status() const;

private:
    Owner owner_ = Owner::None;
    Strategy strategy_ = Strategy::OneCycle;
    Phase phase_ = Phase::Idle, afterRaise_ = Phase::Feed, afterLower_ = Phase::Liquid;
    Request queue_[4]{};
    Can f_{}, m_{}, d_{};
    unsigned count_ = 0, nextSpindle_ = 1;
    uint32_t generation_ = 0, nextId_ = 0, usbSlots_[4]{};
    bool usbNeutral_ = false, lastSingle_ = false, lastBatch_ = false;
    bool uncertain_ = false, inAcquisition_ = false, initial_ = true, grantSeen_ = false;
    int64_t entered_ = 0, grantFloor_ = 0, grantAt_ = 0, closingFloor_ = 0, lastUpdate_ = 0;
    int64_t colorFloor_ = 0, lastColor_ = -1, dischargeFloor_ = 0;
    Color candidate_ = Color::Unknown;
    unsigned colorMatches_ = 0;
    int capacityBefore_ = -1;
    const char* reason_ = "STOPPED";
    Command pending_{}, pendingFeed_{};
    bool mainDone_ = false, feedDone_ = false;
    Op completed_ = Op::None;
    double result_ = NAN;
    int waitingMaterial_ = -1;

    uint32_t id();
    void enter(Phase, int64_t);
    Command issue(Op, int64_t);
    Command tryFeed(const Inputs&);
    Command fail(const char*);
    void captureColor(const Inputs&);
    bool commit(const Inputs&);
    static int bin(Route);
};
