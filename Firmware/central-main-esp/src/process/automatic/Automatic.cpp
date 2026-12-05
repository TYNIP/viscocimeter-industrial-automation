#include "Automatic.h"
#include "config/settings.h"

uint32_t Automatic::id()
{
    if (++nextId_ == 0) ++nextId_;
    return nextId_;
}

bool Automatic::begin(Owner source, const Inputs& in)
{
    if (source == Owner::None || owner_ != Owner::None) return false;
    if (!in.compatible) { reason_ = "PLC contract pending"; return false; }
    if (!in.reconciled || !in.healthy || !in.generation || in.plcTimeoutUs <= 0 ||
        !in.motorsOff || in.xMoving || in.yMoving || in.nextAtUs < 0 || in.nextHigh ||
        in.done || in.side[0] || in.side[1]) {
        reason_ = "Verify machine and PLC idle";
        return false;
    }
    // Reconciliation must be explicitly authorized before beginning a new series.
    const uint32_t previousId = nextId_;
    *this = Automatic{};
    nextId_ = previousId;
    generation_ = in.generation;
    owner_ = source;
    entered_ = lastUpdate_ = in.nowUs;
    reason_ = "READY";
    return true;
}

bool Automatic::setStrategy(Strategy requested)
{
    if (owner_ == Owner::None || (busy() && requested != strategy_)) return false;
    strategy_ = requested;
    return true;
}

bool Automatic::enqueue(Side side)
{
    if (owner_ == Owner::None || count_ == 4 || (strategy_ == Strategy::OneCycle && busy())) return false;
    queue_[count_++] = {id(), side, false};
    return true;
}

bool Automatic::replace(unsigned index, Side side)
{
    if (owner_ == Owner::None || strategy_ != Strategy::Interlock || index >= count_ || queue_[index].reserved)
        return false;
    queue_[index].side = side;
    return true;
}

bool Automatic::usbFrame(bool single, bool batch, const int (&values)[4])
{
    if (owner_ != Owner::LabView) return false;
    for (int value : values) if (value != 0 && value != 1) return false;
    if (single && batch) {
        usbNeutral_ = false;
        lastSingle_ = lastBatch_ = true;
        return false;
    }
    const bool startSingle = single && !lastSingle_;
    const bool startBatch = batch && !lastBatch_;
    lastSingle_ = single;
    lastBatch_ = batch;
    if (startSingle || startBatch) {
        if (!usbNeutral_) return false;
        usbNeutral_ = false;
        if (startSingle) {
            return setStrategy(Strategy::OneCycle) && enqueue(values[0] ? Side::Right : Side::Left);
        }
        if (count_ || !setStrategy(Strategy::Interlock)) return false;
        for (unsigned i = 0; i < 4; ++i) {
            enqueue(values[i] ? Side::Right : Side::Left);
            usbSlots_[i] = queue_[i].id;
        }
    } else if (!single && !batch) {
        usbNeutral_ = true;
    }
    // Source slot identities survive FIFO compaction; consumed or reserved slots cannot be rewritten.
    for (unsigned i = 0; i < count_; ++i)
        for (unsigned j = 0; j < 4; ++j)
            if (queue_[i].id == usbSlots_[j] && !queue_[i].reserved)
                replace(i, values[j] ? Side::Right : Side::Left);
    return true;
}

void Automatic::enter(Phase phase, int64_t now)
{
    phase_ = phase;
    entered_ = now;
    mainDone_ = false;
    completed_ = Op::None;
}

Automatic::Command Automatic::issue(Op op, int64_t now)
{
    if (pending_.id || op == Op::None) return {};
    pending_ = {op, id(), m_.spindle};
    mainDone_ = false;
    completed_ = Op::None;
    if ((op == Op::FeedOff && initial_) || op == Op::DoneOff) closingFloor_ = now;
    return pending_;
}

void Automatic::complete(uint32_t token, bool ok, double mean)
{
    if (!token || owner_ == Owner::None) return;
    if (token == pendingFeed_.id) {
        pendingFeed_ = {};
        feedDone_ = ok;
        if (!ok) stop("FAULT: feeding unconfirmed");
    } else if (token == pending_.id) {
        const auto op = pending_.op;
        pending_ = {};
        if (!ok) { stop("FAULT: operation failed"); return; }
        mainDone_ = true;
        completed_ = op;
        if (op == Op::Measure) result_ = mean;
    }
}

void Automatic::stop(const char* message)
{
    if (phase_ == Phase::Fault && owner_ == Owner::None) return;
    uncertain_ = f_.id || m_.id || d_.id || pendingFeed_.id || phase_ == Phase::Index ||
                 phase_ == Phase::Home || (pending_.id && (pending_.op == Op::RaiseY || pending_.op == Op::LowerY));
    owner_ = Owner::None;
    pending_ = pendingFeed_ = {};
    phase_ = Phase::Fault;
    waitingMaterial_ = -1;
    reason_ = message ? message : "STOPPED";
}

Automatic::Command Automatic::fail(const char* reason)
{
    stop(reason);
    return {};
}

Automatic::Command Automatic::tryFeed(const Inputs& in)
{
    if (!count_ || f_.id || pendingFeed_.id || queue_[0].reserved) return {};
    const auto side = queue_[0].side;
    const int index = int(side);
    if (in.empty[index] != 0) { waitingMaterial_ = index; return {}; }
    // A feed is an independent one-can obligation. Its lifetime extends until this can transfers.
    waitingMaterial_ = -1;
    if (in.side[0] || in.side[1]) return fail("FAULT: feeder already asserted");
    queue_[0].reserved = true;
    f_.id = queue_[0].id;
    f_.side = side;
    feedDone_ = false;
    pendingFeed_ = {side == Side::Left ? Op::FeedLeft : Op::FeedRight, id(), 0};
    return pendingFeed_;
}

void Automatic::captureColor(const Inputs& in)
{
    Can& can = m_;
    if (!can.id || can.color != Color::Unknown || in.xMoving) return;
    if (in.colorAtUs <= colorFloor_ || in.colorAtUs > in.nowUs || in.nowUs - in.colorAtUs >= COLOR_FRESHNESS_US) {
        colorMatches_ = 0;
        candidate_ = Color::Unknown;
        return;
    }
    if (in.colorAtUs <= lastColor_) return;
    const bool first = lastColor_ < 0 || in.colorAtUs - lastColor_ >= COLOR_FRESHNESS_US;
    if (first) { colorMatches_ = 0; candidate_ = Color::Unknown; }
    lastColor_ = in.colorAtUs;
    if (first) return; // this three-filter window may have started at the previous station
    if (in.color == Color::Unknown) { colorMatches_ = 0; candidate_ = Color::Unknown; return; }
    if (in.color != candidate_) { candidate_ = in.color; colorMatches_ = 0; }
    if (++colorMatches_ >= 2) can.color = candidate_;
}

int Automatic::bin(Route route)
{
    switch (route) {
    case Route::Waste: return 0;
    case Route::Low: return 1;
    case Route::High: return 2;
    default: return -1;
    }
}

bool Automatic::commit(const Inputs& in)
{
    if (d_.id || (initial_ ? (!f_.id || m_.id) : (!m_.id || m_.route == Route::None))) return false;
    if (f_.id && (!count_ || !queue_[0].reserved || queue_[0].id != f_.id)) return false;
    if (!initial_) d_ = m_;
    m_ = f_;
    if (f_.id) {
        for (unsigned i = 1; i < count_; ++i) queue_[i - 1] = queue_[i];
        queue_[--count_] = {};
    }
    f_ = {};
    grantSeen_ = feedDone_ = inAcquisition_ = false;
    waitingMaterial_ = -1;
    lastColor_ = -1;
    candidate_ = Color::Unknown;
    colorMatches_ = 0;
    colorFloor_ = in.nowUs;
    if (initial_) m_.spindle = nextSpindle_;
    enter(initial_ ? Phase::Arm : Phase::Discharge, in.nowUs);
    initial_ = false;
    return true;
}

Automatic::Command Automatic::update(const Inputs& in)
{
    if (owner_ == Owner::None) return {};
    if (!in.compatible || !in.healthy || in.generation != generation_ || in.nowUs < lastUpdate_ || in.nextAtUs < 0)
        return fail("FAULT: authorization or link lost");
    lastUpdate_ = in.nowUs;
    if (in.xMoving && phase_ != Phase::Index) return fail("FAULT: unexpected X motion");
    if (in.yMoving && phase_ != Phase::Home && phase_ != Phase::Raise && phase_ != Phase::Lower)
        return fail("FAULT: unexpected Y motion");
    if (!in.referenced && phase_ != Phase::Idle && phase_ != Phase::Prepare && phase_ != Phase::Home)
        return fail("FAULT: Y reference lost");

    const bool waiting = phase_ == Phase::FirstGrant || phase_ == Phase::FinalGrant;
    const bool closing = phase_ == Phase::Transfer || phase_ == Phase::DoneClose || phase_ == Phase::FeedClose;
    if (in.nextRiseUs >= 0 && in.nextRiseUs <= in.nowUs &&
        in.nowUs - in.nextRiseUs < 400000 && in.nextRiseUs > grantFloor_) {
        if (waiting && !grantSeen_) {
            grantSeen_ = true;
            grantAt_ = in.nextRiseUs;
        } else if (!grantSeen_ && !closing) return fail("FAULT: premature NEMA_NEXT");
    }
    if (in.nextHigh && !waiting && !closing && phase_ != Phase::Index) return fail("FAULT: unexpected NEMA_NEXT");
    if (grantSeen_ && !in.nextHigh && in.nextAtUs > grantAt_ &&
        (!closing || !closingFloor_ || in.nextAtUs <= closingFloor_)) return fail("FAULT: grant withdrawn");
    if ((waiting || closing || phase_ == Phase::Discharge) && in.nowUs - entered_ >= in.plcTimeoutUs)
        return fail("FAULT: transfer proof timeout");
    if (in.side[0] && in.side[1]) return fail("FAULT: simultaneous feeders");
    if (f_.id && (in.side[1 - int(f_.side)] || (feedDone_ && !in.side[int(f_.side)] && !closing)))
        return fail("FAULT: feed signal lost");
    if (in.done && phase_ != Phase::FinalGrant && !(phase_ == Phase::Index && !initial_) &&
        !(closing && !initial_)) return fail("FAULT: unexpected DONE");
    if (phase_ == Phase::Index && !initial_) {
        const int index = bin(m_.route);
        // The outgoing can may already have reached the bin during the physical index.
        // A missing report, removal or unrelated count jump invalidates the reserved destination.
        if (index < 0 || in.storageAtUs < 0 || in.storage[index] < capacityBefore_ ||
            in.storage[index] > 2 || in.storage[index] > capacityBefore_ + 1)
            return fail("FAULT: discharge occupancy lost");
    }
    if (phase_ == Phase::Index && !initial_ && !in.done) return fail("FAULT: DONE lost during index");
    if (phase_ == Phase::Index && (!in.referenced || !in.yTop || in.yMoving || !in.motorsOff || !in.fan))
        return fail("FAULT: index interlock lost");

    if ((pending_.op == Op::HomeY || pending_.op == Op::LowerY || pending_.op == Op::RaiseY) &&
        (!in.motorsOff || in.fan != (pending_.op == Op::RaiseY))) return fail("FAULT: Y motion interlock lost");
    if ((pending_.op == Op::Air || pending_.op == Op::Pump) && (!in.yTop || !in.fan))
        return fail("FAULT: upper process position lost");
    if ((pending_.op == Op::Liquid || pending_.op == Op::Measure) && (!in.yBottom || in.fan))
        return fail("FAULT: lower process position lost");

    captureColor(in);
    if (phase_ == Phase::Air && in.procedureActive && pending_.op == Op::Air) inAcquisition_ = true;
    if (inAcquisition_ && in.prefeedAllowed && strategy_ == Strategy::Interlock && !in.xMoving &&
        !f_.id && (phase_ == Phase::Air || phase_ == Phase::Liquid || phase_ == Phase::Measure)) {
        auto cmd = tryFeed(in);
        if (cmd.id || faulted()) return cmd;
    }
    if (pending_.id) return {};
    const auto now = in.nowUs;
    switch (phase_) {
    case Phase::Idle:
        if (count_) { initial_ = true; enter(Phase::Prepare, now); }
        break;
    case Phase::Prepare:
        if (!in.motorsOff || in.done || in.side[0] || in.side[1]) return fail("FAULT: initial outputs");
        afterRaise_ = Phase::Feed;
        enter(in.referenced ? Phase::Raise : Phase::Home, now);
        break;
    case Phase::Home:
        if (!in.searchAllowed && !in.referenced) return fail("FAULT: Y search not commissioned");
        if (!in.motorsOff) return fail("FAULT: motor active during reference");
        if (in.fan) return completed_ == Op::FanOff ? fail("FAULT: FAN OFF") : issue(Op::FanOff, now);
        if (in.referenced) enter(Phase::Raise, now);
        else if (completed_ == Op::HomeY) return fail("FAULT: missing Y reference");
        else return issue(Op::HomeY, now);
        break;
    case Phase::Raise:
    case Phase::Lower: {
        if (!in.motorsOff || in.xMoving) return fail("FAULT: Y motion interlock");
        const bool up = phase_ == Phase::Raise;
        const Op fan = up ? Op::FanOn : Op::FanOff;
        const Op motion = up ? Op::RaiseY : Op::LowerY;
        if (in.fan != up) return completed_ == fan ? fail("FAULT: FAN evidence") : issue(fan, now);
        if (!(up ? in.yTop : in.yBottom)) return completed_ == motion ? fail("FAULT: Y endpoint") : issue(motion, now);
        enter(up ? afterRaise_ : afterLower_, now);
        break;
    }
    case Phase::Feed: {
        if (!in.yTop || !in.motorsOff || !in.fan || in.done) return fail("FAULT: first feed interlock");
        auto cmd = tryFeed(in);
        if (cmd.id) {
            grantFloor_ = now; closingFloor_ = 0;
            enter(Phase::FirstGrant, now);
        }
        return cmd;
    }
    case Phase::FirstGrant:
    case Phase::FinalGrant:
        if (!in.yTop || !in.fan || !in.motorsOff) return fail("FAULT: grant interlock");
        if (!initial_ && (bin(m_.route) < 0 || in.storage[bin(m_.route)] != capacityBefore_))
            return fail("FAULT: destination changed during grant");
        if (!grantSeen_ || !in.nextHigh || in.nextAtUs <= grantFloor_) break;
        if (f_.id && (!feedDone_ || !in.side[int(f_.side)])) break;
        if (in.done == initial_) break;
        dischargeFloor_ = now;
        enter(Phase::Index, now);
        return issue(Op::Index, now);
    case Phase::Index:
        if (completed_ != Op::Index || in.xMoving) return fail("FAULT: index incomplete");
        enter(f_.id ? Phase::FeedClose : Phase::DoneClose, now);
        break;
    case Phase::FeedClose:
        if (completed_ != Op::FeedOff) return issue(Op::FeedOff, now);
        if (in.side[0] || in.side[1]) return fail("FAULT: feed not released");
        enter(initial_ ? Phase::Transfer : Phase::DoneClose, now);
        break;
    case Phase::DoneClose:
        if (completed_ != Op::DoneOff) return issue(Op::DoneOff, now);
        if (in.done) return fail("FAULT: DONE not released");
        enter(Phase::Transfer, now);
        break;
    case Phase::Transfer:
        if (!in.nextHigh && in.closureProven && in.nextAtUs > closingFloor_ && !commit(in)) return fail("FAULT: station identity");
        break;
    case Phase::Arm:
        if (!in.yTop || !in.fan || !in.motorsOff || !m_.id || !m_.spindle)
            return fail("FAULT: AIR position or spindle");
        if (completed_ == Op::Arm) enter(Phase::Air, now);
        else return issue(Op::Arm, now);
        break;
    case Phase::Air:
        if (!in.yTop || !in.fan || !in.motorsOff) return fail("FAULT: AIR interlock");
        if (completed_ != Op::Air) return issue(Op::Air, now);
        afterLower_ = Phase::Liquid;
        enter(Phase::Lower, now);
        break;
    case Phase::Liquid:
        if (!in.yBottom || in.fan || !in.motorsOff) return fail("FAULT: LIQUID interlock");
        if (completed_ != Op::Liquid) return issue(Op::Liquid, now);
        afterRaise_ = Phase::Lower;
        afterLower_ = Phase::Measure;
        enter(Phase::Raise, now);
        break;
    case Phase::Measure:
        if (!in.yBottom || in.fan || !in.motorsOff) return fail("FAULT: MEASURE interlock");
        if (completed_ != Op::Measure) return issue(Op::Measure, now);
        if (!std::isfinite(result_) || result_ < 0) return fail("FAULT: invalid viscosity");
        m_.mean = result_;
        enter(Phase::Decide, now);
        break;
    case Phase::Decide: {
        if (m_.color == Color::Unknown) break;
        const bool high = m_.mean >= VISCOSITY_THRESHOLD_CP;
        if (m_.color == Color::Blue && high && !m_.corrected) {
            afterRaise_ = Phase::Dose;
        } else {
            m_.route = m_.color == Color::Red && high ? Route::High :
                       m_.color == Color::Blue && !high ? Route::Low : Route::Waste;
            afterRaise_ = Phase::Storage;
        }
        enter(Phase::Raise, now);
        break;
    }
    case Phase::Dose:
        if (!in.yTop || !in.fan || !in.motorsOff) return fail("FAULT: water position");
        if (completed_ == Op::Pump) enter(Phase::Arm, now);
        else if (m_.corrected) return fail("FAULT: dose uncertain");
        else { m_.corrected = true; return issue(Op::Pump, now); }
        break;
    case Phase::Storage: {
        const int index = bin(m_.route);
        if (index < 0) return fail("FAULT: missing destination");
        if (in.storageAtUs < 0 || in.storage[index] < 0 || in.storage[index] >= 2) break;
        capacityBefore_ = in.storage[index];
        enter(Phase::RouteSet, now);
        return issue(m_.route == Route::High ? Op::RouteHigh : m_.route == Route::Low ? Op::RouteLow : Op::RouteWaste, now);
    }
    case Phase::RouteSet:
        if (!mainDone_) return fail("FAULT: route unconfirmed");
        enter(Phase::SignalDone, now);
        break;
    case Phase::SignalDone:
        if (!in.yTop || !in.fan || !in.motorsOff || in.xMoving || in.yMoving || in.done)
            return fail("FAULT: DONE interlock");
        if (in.storageAtUs < 0 || in.storage[bin(m_.route)] != capacityBefore_) { enter(Phase::Storage, now); break; }
        if (f_.id && (!feedDone_ || !in.side[int(f_.side)])) break;
        grantFloor_ = now; grantSeen_ = false; closingFloor_ = 0;
        enter(Phase::FinalGrant, now);
        return issue(Op::DoneOn, now);
    case Phase::Discharge: {
        const int index = bin(d_.route);
        if (!d_.id || index < 0) return fail("FAULT: discharge identity");
        if (!in.dischargeClear || in.clearAtUs <= entered_ || in.storageAtUs <= dischargeFloor_ ||
            in.storage[index] != capacityBefore_ + 1) break;
        d_ = {};
        nextSpindle_ = nextSpindle_ % 3 + 1;
        if (m_.id) { m_.spindle = nextSpindle_; enter(Phase::Arm, now); }
        else enter(Phase::Idle, now);
        break;
    }
    case Phase::Fault: break;
    }
    return {};
}

const char* Automatic::status() const
{
    if (owner_ == Owner::None) return reason_;
    if (waitingMaterial_ >= 0 && !f_.id) return waitingMaterial_ ? "WAITING FOR RIGHT CANS" : "WAITING FOR LEFT CANS";
    switch (phase_) {
    case Phase::Idle: return "READY";
    case Phase::Prepare: return "PREPARING";
    case Phase::Home: return "Y REFERENCE";
    case Phase::Raise: return "Y UP";
    case Phase::Lower: return "Y DOWN";
    case Phase::Feed: case Phase::FirstGrant: return "FEEDING";
    case Phase::Index: case Phase::FeedClose: case Phase::DoneClose: case Phase::Transfer: return "STATION TRANSFER";
    case Phase::Arm: case Phase::Air: return "CAL AIR";
    case Phase::Liquid: return "CAL LIQUID";
    case Phase::Measure: return "MEASURING";
    case Phase::Decide: return m_.color == Color::Unknown ? "WAITING FOR COLOR" : "CLASSIFYING";
    case Phase::Dose: return "WATER CORRECTION";
    case Phase::Storage: return "STORAGE FULL / UNKNOWN";
    case Phase::RouteSet: case Phase::SignalDone: case Phase::FinalGrant: case Phase::Discharge: return "CLASSIFYING";
    case Phase::Fault: return reason_;
    }
    return "FAULT";
}
