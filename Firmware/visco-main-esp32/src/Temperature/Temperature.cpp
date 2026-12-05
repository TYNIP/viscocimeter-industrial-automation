#include "Temperature.h"
#include "OneWire.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <cstdio>

static uint8_t crc8(const uint8_t* data, unsigned size) {
    uint8_t crc = 0;
    while (size--) {
        crc ^= *data++;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1) ? 0x8c : 0);
    }
    return crc;
}

Temperature::Reading Temperature::reading(uint32_t now) const {
    Reading r = last_;
    if (r.valid && now - r.acquiredMs >= thermal::staleMs) {
        r.valid = false;
        r.state = State::Stale;
    }
    return r;
}

bool Temperature::report(Fault reason, uint32_t now) {
    auto& previous = logged_[unsigned(reason)];
    if (previous && now - (previous - 1) < 10000) return false;
    previous = now + 1;
    static const char* const names[] = {"GPIO_INIT", "NOT_DETECTED", "PRESENCE_FAILED", "BUS_LOW",
        "ROM_FAMILY", "ROM_CRC", "POWER_MODE_LOW", "RECALL_TIMEOUT", "CONVERT_START_NO_BUSY",
        "CONVERT_NOT_COMPLETE", "CONVERT_TIMEOUT", "SCRATCH_READ", "SCRATCH_CRC",
        "SCRATCH_CONFIG_OR_RESET", "TEMPERATURE_RANGE", "STALE", "HEALTHY"};
    static_assert(sizeof(names)/sizeof(names[0]) == unsigned(Fault::Count));
    const char* name = names[unsigned(reason)];
    if (reason == Fault::Healthy) {
        ESP_LOGI("Temperature", "DS18B20 %s GPIO%d deciC=%d resolution=%u ready_seen_ms=%u validated_ms=%u",
                 everValid_ ? "RECOVERED" : "VALID", thermal::gpio, last_.deciC,
                 thermal::resolution, unsigned(observedReadyMs_), unsigned(now-started_));
    } else if (reason == Fault::RomCRC || reason == Fault::Family) {
        ESP_LOGW("Temperature", "%s family=%02X crc_expected=%02X crc_rx=%02X",
                 name, rom_[0], crc8(rom_,7), rom_[7]);
    } else if (reason >= Fault::ScratchRead && reason <= Fault::Decode) {
        char bytes[3*sizeof(scratch_)]{};
        for (unsigned i=0;i<sizeof(scratch_);++i)
            std::snprintf(bytes+3*i, sizeof(bytes)-3*i, i==8 ? "%02X" : "%02X ", unsigned(scratch_[i]));
        ESP_LOGW("Temperature", "%s pad=[%s] crc_expected=%02X crc_rx=%02X", name, bytes,
                 crc8(scratch_,8), scratch_[8]);
    } else if (reason==Fault::Start || reason==Fault::Busy || reason==Fault::Timeout || reason==Fault::Stale) {
        ESP_LOGW("Temperature", "%s elapsed_ms=%u expected_ms=%u resolution=%u", name,
                 unsigned(now-started_), unsigned(thermal::conversionMs), thermal::resolution);
    } else {
        ESP_LOGW("Temperature", "%s GPIO%d op=%02X",name,thermal::gpio,unsigned(op_));
    }
    return true;
}

void Temperature::fail(Fault reason, uint32_t now) {
    announce_ = true;
    report(reason, now);
    const bool absent = reason==Fault::Init || reason==Fault::Absent ||
                        reason==Fault::Presence || reason==Fault::BusLow;
    last_ = {absent ? State::Unavailable : reason==Fault::Stale ? State::Stale : State::Invalid, false, 0, now};
    configured_ = false;
    phase_ = Phase::Discover;
    due_ = now + thermal::intervalMs;
}

bool Temperature::resetBus(bool discovery, uint32_t now) {
    const auto presence = oneWire::reset();
    if (presence==oneWire::Presence::Present) return true;
    fail(presence==oneWire::Presence::BusLow ? Fault::BusLow :
         discovery ? Fault::Absent : Fault::Presence, now);
    return false;
}

void Temperature::select(Op op, uint32_t now) {
    op_ = op;
    if (!resetBus(false,now)) return;
    if (op==Convert) {
        oneWire::writeByte(0xcc); // Single-drop Convert T, as on Dani's instrument.
        phase_=Phase::Command;
        return;
    }
    oneWire::writeByte(0x55); // Reads/configuration always match the identified ROM.
    index_ = 0;
    phase_ = Phase::Address;
}

void Temperature::update(uint32_t now) {
    if (last_.valid && now-last_.acquiredMs>=thermal::staleMs) {
        last_.valid=false;
        last_.state=State::Stale;
        announce_=true;
        report(Fault::Stale,now);
    }
    switch (phase_) {
    case Phase::Discover:
        if (int32_t(now - due_) < 0) return;
        if (!initialized_) {
            initialized_ = oneWire::setup();
            if (initialized_) ESP_LOGI("Temperature", "DS18B20 GPIO%d, %u-bit polling", thermal::gpio, thermal::resolution);
        }
        if (!initialized_) { fail(Fault::Init, now); return; }
        if (!resetBus(true, now)) return;
        oneWire::writeByte(0x33); // Read ROM is defined for a single-drop bus.
        index_ = 0;
        phase_ = Phase::Identity;
        break;
    case Phase::Identity:
        rom_[index_++] = oneWire::readByte();
        if (index_ < sizeof(rom_)) break;
        if (crc8(rom_, sizeof(rom_))) { fail(Fault::RomCRC, now); break; }
        if (rom_[0] != 0x28) { fail(Fault::Family, now); break; }
        select(Power, now);
        break;
    case Phase::Address:
        oneWire::writeByte(rom_[index_++]);
        if (index_ == sizeof(rom_)) phase_ = Phase::Command;
        break;
    case Phase::Command:
        oneWire::writeByte(op_);
        index_ = 0;
        if (op_ == Power) {
            if (oneWire::readBit()) select(Recall, now);
            else fail(Fault::Power, now); // External VDD is required to poll Convert T.
        } else if (op_ == Read) phase_ = Phase::Scratch;
        else if (op_ == Write) phase_ = Phase::Config;
        else if (op_ == Recall) { started_ = now; phase_ = Phase::Recall; }
        else if (op_ == Convert) {
            started_ = uint32_t(esp_timer_get_time()/1000); // After the last bit of 44h.
            sawBusy_ = !oneWire::readBit();
            reportedBusy_ = false;
            last_.state = State::Pending;
            phase_ = Phase::Wait;
        }
        break;
    case Phase::Recall:
        if (oneWire::readBit()) select(Read, now);
        else if (now - started_ >= thermal::intervalMs) fail(Fault::Recall, now);
        break;
    case Phase::Config:
        // Volatile TH differs from EEPROM. A sensor reset (85 C startup data)
        // restores EEPROM, so even a reset during a conversion is detectable.
        oneWire::writeByte(index_ == 0 ? tag_ : index_ == 1 ? lowAlarm_ : thermal::configuration);
        if (++index_ == 3) { configured_ = true; select(Convert, now); }
        break;
    case Phase::Wait: {
        const uint32_t elapsed = now - started_;
        if (!sawBusy_) {
            if (elapsed >= thermal::conversionMs) fail(Fault::Start, now);
            else sawBusy_ = !oneWire::readBit(); // An initial HIGH alone proves neither success nor failure.
            break;
        }
        if (elapsed < thermal::readAfterMs) break;
        if (elapsed >= thermal::staleMs) { fail(Fault::Stale, now); break; }
        if (!oneWire::readBit()) {
            if (elapsed >= thermal::busyTimeoutMs) fail(Fault::Timeout, now);
            else if (!reportedBusy_) { report(Fault::Busy,now); reportedBusy_=true; }
            break;
        }
        observedReadyMs_ = elapsed;
        completed_ = started_ + thermal::conversionMs; // Late service cannot rejuvenate an old conversion.
        select(Read, now);
        break;
    }
    case Phase::Scratch:
        scratch_[index_++] = oneWire::readByte();
        if (index_ < sizeof(scratch_)) break;
        if (scratch_[7] != 0x10 || scratch_[5] != 0xff) {
            fail(Fault::ScratchRead,now); break;
        }
        if (crc8(scratch_, sizeof(scratch_))) { fail(Fault::ScratchCRC,now); break; }
        if (!configured_) {
            tag_ = scratch_[2] ^ 0xff;
            lowAlarm_ = scratch_[3];
            select(Write, now);
            break;
        }
        {
            const int raw = int16_t(uint16_t(scratch_[1]) << 8 | scratch_[0]);
            if (scratch_[2] != tag_ || scratch_[3] != lowAlarm_ || scratch_[4] != thermal::configuration) {
                fail(Fault::Config,now); break;
            }
            if (raw < -55 * 16 || raw > 125 * 16) { fail(Fault::Decode,now); break; }
            if (now-started_ >= thermal::staleMs) { fail(Fault::Stale,now); break; }
            last_ = {State::Current, true, (raw * 10 + (raw < 0 ? -8 : 8)) / 16, completed_};
            if (announce_ && report(Fault::Healthy,now)) announce_=false;
            everValid_ = true;
            due_ = started_ + thermal::intervalMs;
            phase_ = Phase::Idle;
        }
        break;
    case Phase::Idle:
        if (int32_t(now - due_) >= 0) select(Convert, now);
        break;
    }
}
