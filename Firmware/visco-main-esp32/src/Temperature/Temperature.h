#pragma once
#include "../config/TemperatureConfig.h"

class Temperature {
public:
    enum class State { Unavailable, Pending, Current, Invalid, Stale };
    struct Reading {
        State state = State::Unavailable;
        bool valid = false;
        int deciC = 0;
        uint32_t acquiredMs = 0;
    };
    void update(uint32_t now);
    Reading reading(uint32_t now) const;

private:
    enum class Phase { Discover, Identity, Address, Command, Recall, Config, Wait, Scratch, Idle };
    enum Op : uint8_t { Power = 0xb4, Recall = 0xb8, Read = 0xbe, Write = 0x4e, Convert = 0x44 };
    void select(Op op, uint32_t now);
    enum class Fault : uint8_t { Init, Absent, Presence, BusLow, Family, RomCRC, Power, Recall,
        Start, Busy, Timeout, ScratchRead, ScratchCRC, Config, Decode, Stale, Healthy, Count };
    bool resetBus(bool discovery, uint32_t now);
    bool report(Fault reason, uint32_t now);
    void fail(Fault reason, uint32_t now);
    Phase phase_ = Phase::Discover;
    Op op_ = Recall;
    Reading last_{};
    uint8_t rom_[8]{}, scratch_[9]{}, index_ = 0, tag_ = 0, lowAlarm_ = 0;
    bool initialized_ = false, configured_ = false;
    bool announce_ = true;
    uint32_t observedReadyMs_ = 0;
    bool sawBusy_ = false, reportedBusy_ = false, everValid_ = false;
    uint32_t logged_[unsigned(Fault::Count)]{};
    uint32_t started_ = 0, completed_ = 0, due_ = 0;
};
