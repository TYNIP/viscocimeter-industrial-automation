#include "AutomaticHardware.h"
#include "config/definitions.h"
#include "../../../../iot-extension-esp32/src/IoT/ExtensionSignals.h"
#include "../../../../iot-extension-esp32/src/config/settings.h"
#include "esp_log.h"
#include <algorithm>
#include <inttypes.h>

using In = Automatic::Inputs;
using Op = Automatic::Op;
using Out = extension::Output;
using Input = extension::Input;
using Category = extension::Classification;

namespace {
constexpr int64_t leaseUs = JOYSTICK_TIMEOUT_MS * 1000LL;
constexpr Out fullOutput[]{Out::StorageWasteFull, Out::StorageMediumFull, Out::StorageHighFull};
bool instrumentOp(Op op) { return op == Op::Arm || op == Op::Air || op == Op::Liquid || op == Op::Measure; }
bool feedOp(Op op) { return op == Op::FeedLeft || op == Op::FeedRight; }
bool routeOp(Op op) { return op == Op::RouteHigh || op == Op::RouteLow || op == Op::RouteWaste; }
Category target(Op op) { return op == Op::RouteHigh ? Category::High : op == Op::RouteLow ? Category::Low : Category::Waste; }
Manual::Action action(Op op, unsigned spindle)
{
    if (op == Op::Arm) return Manual::Action::ARM;
    if (op == Op::Air) return Manual::Action::CAL_AIR;
    if (op == Op::Liquid) return Manual::Action::CAL_LIQUID;
    return Manual::measureAction(spindle);
}
}

In AutomaticHardware::inputs(int64_t now, uint32_t bt, const ColorData& color, const uint8_t (&sections)[3],
                            int64_t visionUs, const AutomaticSite& site, bool permitted) const
{
    In in;
    in.nowUs = now;
    in.generation = radio_.extensionGeneration();
    in.compatible = limits_.revision == 1 && limits_.handshakeMs && limits_.feedMs &&
                    limits_.routeMs >= 0 && site.runPermission;
    in.reconciled = site.reconciled;
    in.prefeedAllowed = site.prefeedClear;
    in.searchAllowed = limits_.homeMs != 0;
    in.plcTimeoutUs = int64_t(limits_.handshakeMs) * 1000;
    const auto y = y_.travelStatus();
    in.xMoving = x_.isMoving();
    in.yMoving = y.moving;
    in.referenced = y.referenced;
    in.yBottom = y.lowerConfirmed && !y.moving;
    in.yTop = y.referenced && !y.limitHigh && y.steps == NEMA_Y_MAX_STEPS && !y.moving;
    const auto stopped = radio_.extensionStopped();
    const bool ownedProcedure = procedure_.id && instrument_.busy() &&
        instrument_.currentAction() == action(procedure_.op,procedure_.spindle) &&
        instrument_.selectedSpindle() == procedure_.spindle && bt == bt_;
    in.healthy = permitted && bt && (!bt_ || bt == bt_) && radio_.extensionConnected() &&
                 !radio_.extensionEmergencyLatched() && !x_.travelStatus().fault && !y.fault &&
                 (!instrument_.remoteStopUnconfirmed() || ownedProcedure) && !instrument_.regulating() &&
                 (armedIo_ ? stopped.valid && !stopped.high : stopped.valid || ticket_);
    in.motorsOff = true;
    for (unsigned n = 1; n <= 3; ++n) {
        const auto state = instrument_.motorState(n);
        in.healthy &= state == Manual::MOTOR_OFF || state == Manual::MOTOR_ON;
        if (state == Manual::MOTOR_ON)
            in.healthy &= ownedProcedure && procedure_.op != Op::Arm && n == procedure_.spindle;
        in.motorsOff &= state == Manual::MOTOR_OFF;
    }
    const auto next = radio_.getExtensionInput(Input::NemaNext);
    in.nextAtUs = next.valid ? next.receivedAt : -1;
    in.nextHigh = next.high;
    in.closureProven = close_ && next.valid && !next.high && next.cause == close_;
    const auto left = radio_.getExtensionInput(Input::LeftEmpty);
    const auto right = radio_.getExtensionInput(Input::RightEmpty);
    in.empty[0] = left.valid ? int(left.high) : -1;
    in.empty[1] = right.valid ? int(right.high) : -1;
    const auto output = [&](Out pin) {
        const auto state = radio_.getExtensionOutput(pin);
        in.healthy &= state.valid;
        return state.high;
    };
    in.fan = output(Out::Fan);
    in.done = output(Out::MeasurementDone);
    in.side[0] = output(Out::LeftRequest);
    in.side[1] = output(Out::RightRequest);
    const bool pump = output(Out::Pump);
    if (pump && io_.op != Op::Pump) in.healthy = false;
    for (unsigned i = 0; i < 3; ++i) in.storage[i] = visionUs >= 0 ? sections[i] : 3;
    in.storageAtUs = visionUs;
    in.dischargeClear = site.dischargeClearUs >= 0 || (site.destinationArrivalProvesClear && visionUs >= 0);
    in.clearAtUs = site.destinationArrivalProvesClear ? std::max(visionUs, site.dischargeClearUs) : site.dischargeClearUs;
    if (color.updatedAtUs > 0 && color.updatedAtUs <= now && now-color.updatedAtUs < COLOR_FRESHNESS_US) {
        in.colorAtUs = color.updatedAtUs;
        if (color.valid && color.color == Color::RED) in.color = Automatic::Color::Red;
        if (color.valid && color.color == Color::BLUE) in.color = Automatic::Color::Blue;
    }
    uint32_t elapsed = 0;
    in.procedureActive = procedure_.op == Op::Air && instrument_.selectedSpindle() == procedure_.spindle &&
                         instrument_.activeAcquisition(elapsed) == visc::Air;
    if (heldRoute_ != Category::None && (seq_.measuring().route != Automatic::Route::None || seq_.discharging().id))
        in.healthy &= radio_.extensionClassification().value == heldRoute_;
    return in;
}

void AutomaticHardware::reset()
{
    motion_ = procedure_ = io_ = deferredIo_ = {};
    bt_ = ticket_ = open_ = close_ = ioGeneration_ = 0;
    rise_ = pumpHigh_ = routeApplied_ = contactAt_ = -1;
    mirror_ = -1;
    armedIo_ = ack_ = seenRise_ = false;
    heldRoute_ = Category::None;
}

void AutomaticHardware::event(Input input, int64_t at, uint32_t cause, int64_t now, [[maybe_unused]] uint32_t id)
{
    if (seq_.owner() == Automatic::Owner::None) return;
    if (input == Input::EmergencyStop || input == Input::ResetInitial || input == Input::EmergencyResume) {
        seq_.stop("PLC safety/reset event");
        return;
    }
    if (input != Input::NemaNext) return;
    if (at < 0 || at > now || now-at >= NEMA_NEXT_LIFETIME_US) {
        ESP_LOGW("Automatic", "NEMA_NEXT rejected id=%" PRIu32 " generation=%" PRIu32 ": stale or invalid receive time",
                 id, radio_.extensionGeneration());
        return;
    }
    if (cause && cause == open_ && seenRise_) {
        ESP_LOGW("Automatic", "NEMA_NEXT rejected id=%" PRIu32 " generation=%" PRIu32 ": grant already consumed",
                 id, radio_.extensionGeneration());
        return;
    }
    const auto phase = seq_.phase();
    if (!open_ || cause != open_ || (phase != Automatic::Phase::FirstGrant && phase != Automatic::Phase::FinalGrant)) {
        ESP_LOGW("Automatic", "NEMA_NEXT rejected id=%" PRIu32 " generation=%" PRIu32
                 " phase=%u cause=%" PRIu32 " expected=%" PRIu32,
                 id, radio_.extensionGeneration(), unsigned(phase), cause, open_);
        seq_.stop("FAULT: unauthorized NEMA_NEXT");
        return;
    }
    seenRise_ = true;
    rise_ = at;
    ESP_LOGI("Automatic", "NEMA_NEXT accepted id=%" PRIu32 " generation=%" PRIu32 " grant=%" PRIu32,
             id, radio_.extensionGeneration(), cause);
}

bool AutomaticHardware::waterSound(int64_t now, uint32_t& elapsed) const
{
    const auto level = radio_.getExtensionOutput(Out::Pump);
    if (!armedIo_ || io_.op != Op::Pump || pumpHigh_ < 0 || !level.valid || !level.high) return false;
    elapsed = uint32_t((now-pumpHigh_)/1000);
    return true;
}

bool AutomaticHardware::startIo(const In& in)
{
    const auto op = io_.op;
    sent_ = in.nowUs;
    ack_ = false;
    if (!armedIo_) ticket_ = radio_.clearExtensionStop();
    else if (mirror_ >= 0) ticket_ = radio_.setExtensionOutput(fullOutput[mirror_], mirrorHigh_);
    else if (feedOp(op)) ticket_ = radio_.automaticFeed(op == Op::FeedLeft, !seq_.measuring().id, limits_.feedMs);
    else if (op == Op::FeedOff) ticket_ = radio_.closeAutomaticFeed();
    else if (op == Op::DoneOn || op == Op::DoneOff) ticket_ = radio_.automaticDone(op == Op::DoneOn);
    else if (routeOp(op)) ticket_ = radio_.selectClassification(target(op));
    else if (op == Op::Pump) ticket_ = radio_.startAutomaticPump();
    else if (op == Op::FanOn || op == Op::FanOff) ticket_ = radio_.setExtensionOutput(Out::Fan, op == Op::FanOn);
    if (armedIo_ && mirror_ < 0 && ticket_) {
        if ((feedOp(op) && !seq_.measuring().id) || op == Op::DoneOn) {
            open_ = ticket_; close_ = 0; seenRise_ = false;
        }
        if ((op == Op::FeedOff && !seq_.measuring().id) || op == Op::DoneOff) close_ = ticket_;
    }
    return ticket_ != 0;
}

void AutomaticHardware::serviceIo(const In& in)
{
    if (!ticket_) return;
    if (!ack_) {
        uint32_t id;
        channel::ExtensionResult result;
        if (radio_.readExtensionResult(id, result) && id == ticket_) {
            if (result != channel::ExtensionResult::Ok) { seq_.stop("FAULT: IoT rejected command"); return; }
            ack_ = true;
        }
    }
    const auto op = io_.op;
    if (armedIo_ && mirror_ < 0 && op == Op::Pump) {
        const auto pump = radio_.getExtensionOutput(Out::Pump);
        if (pump.valid && pump.high && pump.receivedAt >= sent_ && pumpHigh_ < 0) pumpHigh_ = pump.receivedAt;
    }
    const int64_t extra = armedIo_ && mirror_ < 0 && op == Op::Pump ? int64_t(PUMP_TIME_MS)*1000 :
                          routeApplied_ >= 0 ? int64_t(limits_.routeMs)*1000 : 0;
    if (in.nowUs - sent_ >= ARDUINO_PANEL_CONFIRM_US + extra) { seq_.stop("FAULT: IoT readback timeout"); return; }
    if (!ack_) return;
    const auto verified = [&](Out pin, bool high) {
        const auto v = radio_.getExtensionOutput(pin);
        return v.valid && v.high == high && v.receivedAt >= sent_;
    };
    if (!armedIo_) {
        const auto v = radio_.extensionStopped();
        if (!v.valid || v.high || v.receivedAt < sent_) return;
        armedIo_ = true; ticket_ = 0;
        return;
    }
    if (mirror_ >= 0) {
        if (!verified(fullOutput[mirror_], mirrorHigh_)) return;
        mirror_ = -1; ticket_ = 0;
        return;
    }
    if (routeOp(op)) {
        const auto v = radio_.extensionClassification();
        if (v.value != target(op) || v.receivedAt < sent_) {
            if (routeApplied_ >= 0) seq_.stop("FAULT: servo route lost");
            return;
        }
        if (routeApplied_ < 0) routeApplied_ = in.nowUs;
        if (in.nowUs - routeApplied_ < int64_t(limits_.routeMs)*1000) return;
        heldRoute_ = v.value; routeApplied_ = -1;
    } else if (op == Op::Pump) {
        const auto v = radio_.getExtensionOutput(Out::Pump);
        if (pumpHigh_ < 0 || !v.valid || v.high || v.receivedAt <= pumpHigh_) return;
        if (v.cause != ticket_) { seq_.stop("FAULT: water dose unconfirmed"); return; }
        pumpHigh_ = -1;
    } else if (op == Op::FeedOff) {
        if (!verified(Out::LeftRequest, false) || !verified(Out::RightRequest, false)) return;
    } else {
        const auto pin = feedOp(op) ? (op == Op::FeedLeft ? Out::LeftRequest : Out::RightRequest) :
                         op == Op::DoneOn || op == Op::DoneOff ? Out::MeasurementDone : Out::Fan;
        if (!verified(pin, op != Op::FanOff && op != Op::DoneOff)) return;
    }
    seq_.complete(io_.id, true);
    io_ = deferredIo_; deferredIo_ = {};
    ticket_ = 0;
}

void AutomaticHardware::start(Command c, const In& in)
{
    if (instrumentOp(c.op)) {
        if (procedure_.id || (c.op == Op::Arm && (!instrument_.enableAutomaticProcedures() ||
            !instrument_.selectSpindle(c.spindle))) || instrument_.selectedSpindle() != c.spindle ||
            !instrument_.available(action(c.op,c.spindle)) || !instrument_.start(action(c.op,c.spindle))) {
            seq_.complete(c.id,false); return;
        }
        procedure_ = c;
    } else if (c.op == Op::Index || c.op == Op::HomeY || c.op == Op::RaiseY || c.op == Op::LowerY) {
        const auto y = y_.travelStatus();
        const auto up = NEMA_Y_POSITIVE_IS_UP ? 1 : -1;
        lease_ = in.nowUs + leaseUs;
        bool ok = !motion_.id && !in.xMoving && !in.yMoving && in.motorsOff;
        if (ok && c.op == Op::Index) ok = in.yTop && in.fan &&
            x_.moveSteps(NEMA_X_STATION_PULSES, NEMA_X_STATION_DIR*NEMA_X_MAX_SPEED, lease_);
        else if (ok && c.op == Op::HomeY) {
            ok = in.searchAllowed && !in.fan;
            if (ok) {
                end_ = in.nowUs + int64_t(limits_.homeMs)*1000;
                y_.setSpeed(-up*NEMA_Y_HOMING_SPEED, std::min(end_,lease_));
            }
        } else if (ok) {
            const bool raising = c.op == Op::RaiseY;
            const int64_t distance = raising ? NEMA_Y_MAX_STEPS-y.steps : y.steps;
            ok = in.referenced && in.fan == raising && distance > 0 && distance <= NEMA_Y_MAX_STEPS &&
                 y_.moveSteps(uint32_t(distance), (raising ? up : -up)*NEMA_Y_MAX_SPEED, lease_);
        }
        if (!ok) { seq_.complete(c.id,false); return; }
        contactAt_ = -1; motion_ = c;
    } else if (!io_.id) io_ = c;
    else if (!deferredIo_.id) deferredIo_ = c;
    else seq_.stop("FAULT: competing IoT commands");
}

void AutomaticHardware::motion(const In& in)
{
    const auto op = motion_.op;
    if (!motion_.id) return;
    auto& axis = op == Op::Index ? x_ : y_;
    const bool lower = op == Op::LowerY || op == Op::HomeY;
    const bool interlock = in.motorsOff && (op == Op::Index ? in.yTop && in.fan && in.nextHigh :
        !in.xMoving && in.fan == (op == Op::RaiseY) && (op == Op::HomeY ? in.searchAllowed : in.referenced));
    if (!interlock || in.nowUs >= lease_ || (op == Op::HomeY && in.nowUs >= end_)) {
        axis.stop(); seq_.complete(motion_.id,false); motion_ = {}; return;
    }
    lease_ = in.nowUs + leaseUs;
    if (op == Op::HomeY) {
        if (!in.yBottom && !y_.travelStatus().limitHigh) {
            if (!axis.isMoving()) { seq_.complete(motion_.id,false); motion_ = {}; return; }
            axis.setSpeed(-(NEMA_Y_POSITIVE_IS_UP ? 1 : -1)*NEMA_Y_HOMING_SPEED, std::min(end_,lease_));
            return;
        }
    } else if (axis.refreshMoveDeadline(lease_)) return;
    if (lower && !in.yBottom && y_.travelStatus().limitHigh) {
        if (contactAt_ < 0) contactAt_ = in.nowUs;
        if (in.nowUs-contactAt_ < leaseUs) return; // allow the driver's stable lower-reference decision
    }
    const bool ok = lower ? in.yBottom : axis.moveCompleted() && (op == Op::Index || in.yTop);
    axis.stop(); seq_.complete(motion_.id,ok); motion_ = {};
}

void AutomaticHardware::service(In in, uint32_t bt)
{
    if (seq_.owner() == Automatic::Owner::None) return;
    if (!bt_) { bt_ = bt; ioGeneration_ = in.generation; }
    if (!in.healthy || !in.compatible || !bt || bt != bt_ || in.generation != ioGeneration_) {
        seq_.stop("FAULT: Automatic link/interlock lost"); return;
    }
    in.nextRiseUs = rise_; rise_ = -1;
    if (seq_.phase() == Automatic::Phase::Index && seq_.measuring().id &&
        radio_.extensionClassification().value != heldRoute_) { seq_.stop("FAULT: route lost during index"); return; }
    serviceIo(in);
    if (seq_.faulted()) return;
    motion(in);
    if (procedure_.id && !instrument_.busy()) {
        const auto r = instrument_.result();
        const auto& m = instrument_.measurement();
        bool ok = r.complete && r.action == action(procedure_.op,procedure_.spindle) &&
                  r.error == Manual::Error::NONE && in.motorsOff;
        if (procedure_.op == Op::Measure)
            ok &= m.phase == Measurement::Complete && m.epoch == bt && m.spindle == procedure_.spindle;
        seq_.complete(procedure_.id,ok,m.mean);
        procedure_ = {};
    }
    if (seq_.owner() == Automatic::Owner::None) return;
    const auto c = seq_.update(in);
    if (!seq_.discharging().id && seq_.measuring().route == Automatic::Route::None) heldRoute_ = Category::None;
    if (seq_.faulted() || (!seq_.busy() && !armedIo_)) return;
    if (c.id) start(c,in);
    if (ticket_ || seq_.faulted()) return;
    // FULL indications share the one acknowledged IoT command channel. Unknown is unavailable.
    if (armedIo_ && (!io_.id || io_.op == Op::DoneOn)) for (int i=0; i<3; ++i) {
        const auto v = radio_.getExtensionOutput(fullOutput[i]);
        const bool full = in.storage[i] >= 2;
        if (!v.valid || v.high != full) { mirror_ = i; mirrorHigh_ = full; break; }
    }
    if ((!armedIo_ || io_.id || mirror_ >= 0) && !startIo(in)) seq_.stop("FAULT: IoT command unavailable");
}
