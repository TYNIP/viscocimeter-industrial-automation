#include "Manual.h"
#include "config/definitions.h"
#include "config/settings.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <cstdio>
#include <charconv>
#include <cstring>
#include <initializer_list>

namespace {
using Action = Manual::Action;
bool motorSwitch(Action action) { return action >= Action::MOTOR1ON && action <= Action::MOTOR3OFF; }
unsigned motorNumber(Action a) { return (unsigned(a) - unsigned(Action::MOTOR1ON)) / 2 + 1; }
bool procedureState(int state) { return state>=visc::Air && state<=visc::Measure; }
// Only static, known instrument codes may reach the Nextion status command.
const char* pidFailure(const char* code) {
    for (const char* known : {"PID_RANGE","PID_UNAVAILABLE","PID_OVERSPEED","HARDWARE","ENCODER",
                              "NO_ROTATION","RPM_LOST","OWNER","STATE","DISARMED","NOT_READY",
                              "BUSY","INVALID","ID_CONFLICT","STALE"})
        if (!strcmp(code,known)) return known;
    return "PID REJECTED";
}
const char* rotationFailure(const char* code) {
    if (!strcmp(code,"SPEED_CONFIG")) return "CHECK SPEED CONFIG";
    if (!strcmp(code,"ENCODER")) return "ENCODER INVALID";
    if (!strcmp(code,"NO_ROTATION")) return "NO ROTATION";
    if (!strcmp(code,"RPM_UNSTABLE")) return "RPM NOT STABLE";
    if (!strcmp(code,"RPM_LOST")) return "ROTATION LOST";
    return nullptr;
}
}

Manual::Action Manual::motorAction(unsigned motor, bool on)
{
    return motor >= 1 && motor <= 3 ? Action(int(Action::MOTOR1ON) + (motor - 1) * 2 + !on) : Action::NONE;
}

Manual::Action Manual::measureAction(unsigned motor)
{
    return motor >= 1 && motor <= 3 ? Action(int(Action::MEASURE1) + motor - 1) : Action::NONE;
}

bool Manual::statusFresh() const
{
    return ready_ && haveStatus_ && bluetooth_ && session_ == bluetooth_->session() &&
           nowMs() - motorsAt_ < visc::leaseMs && nowMs() - pongAt_ < visc::leaseMs;
}

Manual::MotorState Manual::motorState(unsigned n) const
{
    if (!statusFresh() || n < 1 || n > 3 || !(applied_.known & (1 << (n-1)))) return UNKNOWN;
    return applied_.mask & (1 << (n-1)) ? MOTOR_ON : MOTOR_OFF;
}
bool Manual::softwareMotor(unsigned) const { return false; }
Manual::MotorState Manual::motorControlState(unsigned n) const
{
    return bluetoothPending_ && motorSwitch(action_) && motorNumber(action_)==n ? PENDING : motorState(n);
}
bool Manual::motorRunning() const { return applied_.mask != 0; }

visc::State Manual::activeAcquisition(uint32_t& elapsedMs) const
{
    elapsedMs = 0;
    if (!busy() || !armed_ || stopping_ || !statusFresh()) return visc::Off;
    if (measurement_.phase == Measurement::Collecting) {
        elapsedMs = nowMs() - measurement_.started;
        if (elapsedMs < MEASUREMENT_WINDOW_MS) return visc::Measure;
    } else if (timing_) {
        elapsedMs = nowMs() - acquiredAt_;
        if (elapsedMs < acquisitionMs) return requested_.state == visc::Air ? visc::Air : visc::Liquid;
    }
    return visc::Off;
}

int Manual::measurementSource() const
{
    return statusFresh() && armed_ && !stopping_ &&
           (measurement_.phase == Measurement::WaitingSample || measurement_.phase == Measurement::Collecting)
           ? measurement_.spindle : 0;
}

const char* Manual::instrumentStatus() const
{
    if (result_.error==Error::ACQUISITION_FAILED || result_.error==Error::ROTATION_FAILED ||
        (faultReason_ && (result_.error==Error::REMOTE_FAILED ||
                          result_.error==Error::ACK_TIMEOUT || result_.error==Error::OPERATION_TIMEOUT))) {
        snprintf(progress_,sizeof(progress_),"%s - %s",faultReason_ ? faultReason_ : "ACQUISITION FAILED",
                 stopping_ ? "checking OFF" : remoteStopUnconfirmed_ ? "STOP UNCONFIRMED" : "press ARM to retry");
        return progress_;
    }
    if (result_.error==Error::REMOTE_FAILED &&
        (result_.action==Action::CAL_AIR || result_.action==Action::CAL_LIQUID ||
         result_.action==Action::CALIBRATE)) {
        if (stopping_) return "CALIBRATION FAILED - checking OFF";
        return remoteStopUnconfirmed_ ? "CALIBRATION FAILED - STOP UNCONFIRMED" : "CALIBRATION FAILED";
    }
    if (measurement_.phase == Measurement::StopUnconfirmed && remoteStopUnconfirmed_) return "STOP UNCONFIRMED";
    if (measurement_.phase == Measurement::CheckingOff) return "Checking measurement OFF";
    if (measurement_.phase == Measurement::Collecting) {
        const auto elapsed = nowMs() - measurement_.started;
        const auto left = elapsed < MEASUREMENT_WINDOW_MS ? MEASUREMENT_WINDOW_MS - elapsed : 0;
        snprintf(progress_,sizeof(progress_),"MEASURING - %u s",unsigned((left+999)/1000));
        return progress_;
    }
    if (measurement_.phase == Measurement::WaitingSample) return "Waiting for valid measurement";
    if (!bluetooth_ || !bluetooth_->session()) return "DISCONNECTED - waiting for link";
    if (!ready_ || !haveStatus_ || recovering_) return "SYNCHRONIZING - checking OFF";
    if (timing_) {
        const auto elapsed=nowMs()-acquiredAt_;
        if (elapsed>=acquisitionMs) return "Checking reference...";
        const unsigned seconds=(acquisitionMs-elapsed+999)/1000;
        snprintf(progress_,sizeof(progress_),"CAL %s - %u s",requested_.state==visc::Air?"AIR":"LIQUID",seconds);
        return progress_;
    }
    if (remoteStopUnconfirmed_ && !bluetoothPending_) return "STOP unconfirmed";
    if (!statusFresh()) return "Viscometer unavailable";
    if (procedureRejection_ && nowMs()-rejectionAt_<3000) return procedureRejection_;
    if (!armed_ && measurement_.phase==Measurement::Complete) return "MEASUREMENT COMPLETE - press ARM";
    if (!armed_ && measurement_.phase==Measurement::Invalid) return "MEASUREMENT INVALID - press ARM";
    if (!armed_) return "CONNECTED - DISARMED. Press ARM";
    if (busy() && procedureState(requested_.state)) {
        if (!requested_.mask) return "Stopping motor - checking reference";
        if (!acknowledged_ || applied_.state!=requested_.state || applied_.mask!=requested_.mask)
            return "Starting selected motor";
        if (!(applied_.flags&visc::Rotation)) return "Waiting for spindle rotation";
        return "Waiting for filtered acquisition";
    }
    if (liquidReady_) return "LIQUID READY - press MEASURE";
    if (applied_.flags&visc::K) return "AIR COMPLETE - immerse for LIQUID";
    return "READY - ARMED. Select spindle";
}

bool Manual::selectSpindle(unsigned n)
{
    if (!enabled_ || busy() || state_ != State::IDLE || remoteStopUnconfirmed_ || n<1 || n>3) return false;
    if ((applied_.flags&visc::K) && selection_!=n) {
        procedureRejection_="STOP to change calibrated spindle"; rejectionAt_=nowMs();
        return false;
    }
    procedureRejection_=nullptr;
    selection_=n;
    return true;
}

bool Manual::setup(SimpleNEMA& x, SimpleNEMA& y, SimpleBluetooth& bluetooth)
{
    if (nemaX_) return false;
    nemaX_ = &x;
    nemaY_ = &y;
    bluetooth_ = &bluetooth;
    lastUpdate_ = nowMs();
    onRelease();
    return true;
}

bool Manual::setEnabled(bool enabled, bool labViewOwner)
{
    if (!enabled) {
        stop();
        return true;
    }
    if (!bluetooth_ || state_ != State::IDLE || remoteStopUnconfirmed_) {
        rejection_ = Error::NOT_READY;
        return false;
    }
    uint32_t session = bluetooth_->session();
    if (enabled_ && session == enabledSession_) return labViewOwner_ == labViewOwner;
    labViewOwner_ = labViewOwner;

    onRelease();
    enabledSession_ = session;
    enabled_ = true;
    lastUpdate_ = nowMs();
    rejection_ = Error::NONE;
    return true;
}

bool Manual::enableAutomaticProcedures()
{
    if (!statusFresh() || state_ != State::IDLE || armed_ || stopping_ || remoteStopUnconfirmed_ ||
        regulating() || applied_.known != 7 || applied_.mask || applied_.state != visc::Off) return false;
    // Both Automatic interfaces use ordinary ARM, even after a checked USB PID shutdown.
    labViewOwner_ = false;
    return setEnabled(true);
}

void Manual::serviceLink(bool recoverOnPage)
{
    if (!bluetooth_) return;
    const auto now=nowMs(), session=bluetooth_->session();
    if (!recoverOnPage) recovering_=false;
    if (session!=session_) {
        if (session_ && recoverOnPage && (enabled_ || measurement_.phase==Measurement::StopUnconfirmed)) {
            recovering_=true;
            taggedStop_=true;
            remoteStopUnconfirmed_=true;
            fail(Error::LINK_LOST,false);
            enabledSession_=0;
        } else if (session_ && (armed_ || bluetoothPending_ || stopping_)) {
            remoteStopUnconfirmed_=true;
            fail(Error::LINK_LOST,false);
        }
        measurement_.interrupt();
        measurement_.clock={};
        procedureRejection_=nullptr;
        timing_=false;
        stopping_=bluetoothPending_=ready_=armed_=haveStatus_=liquidReady_=false;
        applied_={}; requested_={}; regulation_={}; selection_=0;
        if (session) ESP_LOGI("Viscometer","SPP session=%u synchronizing",unsigned(session));
        session_=session; lastTransaction_=ping_=pong_=0;
        pongAt_=now; pingAt_=now-visc::heartbeatMs;
    }
    if (!session_) return;
    if (now-pongAt_>=visc::leaseMs || (ready_ && now-motorsAt_>=visc::leaseMs)) {
        ESP_LOGW("Viscometer","LEASE_EXPIRED epoch=%u pong_age_ms=%u status_age_ms=%u",unsigned(session_),unsigned(now-pongAt_),unsigned(now-motorsAt_));
        bluetooth_->disconnect();
        return;
    }
    if (now-pingAt_>=visc::heartbeatMs) {
        char line[48];
        if (!ready_) snprintf(line,sizeof(line),"HELLO=%u,%u",unsigned(visc::protocolVersion),unsigned(session_));
        else {
            if (ping_==UINT32_MAX) { bluetooth_->disconnect(); return; }
            ++ping_;
            pingSent_[ping_ % pingSlots]=now;
            snprintf(line,sizeof(line),"PING=%u,%u",unsigned(session_),unsigned(ping_));
        }
        pingAt_=now;
        if (!bluetooth_->send(line,session_)) bluetooth_->disconnect();
    }
    updateBluetooth();
}

void Manual::update()
{
    uint32_t now = nowMs();
    if (enabled_) {
        uint32_t session = bluetooth_->session();
        bool lost = enabledSession_ && session != enabledSession_;
        if (bluetoothPending_ && now - lastUpdate_ >= visc::leaseMs) lost = true;
        if (lost) fail(Error::LINK_LOST);
        else enabledSession_ = session; // Permitir conectar Bluetooth durante uso local sin enlace previo.
    }
    lastUpdate_ = now;
    if (regulation_.id && now-(regulation_.sampled ? regulation_.earliest : regulation_.confirmed)>=visc::leaseMs)
        fail(Error::REMOTE_FAILED);

    if (joystickActive_) {
        if (!enabled_ || state_ != State::IDLE || now - joystickAt_ >= JOYSTICK_TIMEOUT_MS) onRelease();
    }
    if (bluetoothPending_ && requested_.state==visc::Measure && measurement_.phase==Measurement::Invalid) {
        abortProcedure(Error::ROTATION_FAILED,"RPM INVALID");
    } else if (measurement_.phase==Measurement::Collecting && !timing_) {
        timing_=true;
        windowStarted();
    } else if (timing_ && requested_.state!=visc::Measure && now-acquiredAt_>=acquisitionMs) {
        auto park=requested_;
        park.state=visc::Liquid;
        park.mask=0;
        if (!statusFresh() || !transmit(park)) fail(Error::LINK_LOST);
    }
    if (measurement_.phase==Measurement::Collecting && now-measurement_.started>=MEASUREMENT_WINDOW_MS) {
        measurement_.close();
        cancelRemote(true);
        if (!stopping_) fail(Error::STOP_UNCONFIRMED,false);
    }
    if (bluetooth_) updateBluetooth();
}

bool Manual::joystickAvailable() const
{
    return enabled_ && state_ == State::IDLE && !remoteStopUnconfirmed_ &&
           (!enabledSession_ || bluetooth_->session() == enabledSession_);
}

void Manual::onJoystick(int x, int y) { onJoystick(x, y, nowMs()); }

void Manual::onJoystick(int x, int y, uint32_t receivedMs)
{
    const int64_t nowUs = esp_timer_get_time();
    const uint32_t ageMs = uint32_t(nowUs / 1000) - receivedMs;
    if (!joystickAvailable()) {
        onRelease();
        return;
    }
    if (x < -100 || x > 100 || y < -100 || y > 100) {
        onRelease();
        return;
    }
    if (ageMs >= JOYSTICK_TIMEOUT_MS || !newerJoystickEvidence(receivedMs)) {
        onRelease();
        return;
    }

    if (x >= -JOYSTICK_DEADZONE && x <= JOYSTICK_DEADZONE) x = 0;
    if (y >= -JOYSTICK_DEADZONE && y <= JOYSTICK_DEADZONE) y = 0;
    // Proyectar el gesto al eje predominante: una pequena desviacion del dedo
    // no debe detener ambos NEMA. Nunca se ordenan los dos ejes a la vez.
    int magnitudeX = x < 0 ? -x : x;
    int magnitudeY = y < 0 ? -y : y;
    if (magnitudeX > magnitudeY) y = 0;
    else if (magnitudeY > magnitudeX) x = 0;
    joystickAt_ = receivedMs;
    joystickActive_ = false;

    // Centro o diagonal sin predominio: mantener ambos ejes detenidos.
    if ((x != 0 && y != 0) || (x == 0 && y == 0)) {
        stopMotors();
        joystickFloor_ = receivedMs;
        return;
    }
    joystickActive_ = true;
    const int64_t deadlineUs = nowUs - nowUs % 1000 + (JOYSTICK_TIMEOUT_MS - ageMs) * 1000LL;
    // Detener primero el eje inactivo; conservar el acumulador del activo
    // entre muestras para no perder los pasos a baja velocidad.
    if (x != 0) {
        nemaY_->stop();
        nemaX_->setSpeed(x * NEMA_X_MAX_SPEED / 100, deadlineUs);
    } else {
        nemaX_->stop();
        nemaY_->setSpeed(y * NEMA_Y_MAX_SPEED / 100, deadlineUs);
    }
}

void Manual::onRelease()
{
    stopMotors();
    joystickActive_ = false;
    joystickFloor_ = nowMs();
}

bool Manual::available(Action a)
{
    if (!enabled_ || state_ != State::IDLE || remoteStopUnconfirmed_ || !statusFresh() || applied_.known!=7) return false;
    if (a==Action::ARM) return !armed_ && applied_.state==visc::Off && !applied_.mask;
    if (a==Action::OFF) return true;
    if (!armed_ || regulating()) return false;
    const bool independent=applied_.state==visc::Off || applied_.state==visc::Motors || applied_.state==visc::Liquid;
    const bool reference=(applied_.flags&visc::K) && selection_ && applied_.spindle==int(selection_-1);
    if (motorSwitch(a)) {
        const unsigned n=motorNumber(a);
        return independent && a!=motorAction(n,motorState(n)==MOTOR_ON);
    }
    if (!selection_) return false;
    if (a==Action::CAL_AIR || a==Action::CALIBRATE) return independent && !(applied_.flags&visc::K);
    if (a==Action::CAL_LIQUID) return independent && reference && !liquidReady_;
    return (a==measureAction(selection_) || a==Action::MEASURE) && independent && reference && liquidReady_;
}

bool Manual::regulationMatches(const visc::PidParameters& p) const
{
    if (p.mask()!=regulation_.parameters.mask()) return false;
    for (unsigned n=0;n<3;++n)
        if (p.target[n]!=regulation_.parameters.target[n] || p.gains[n]!=regulation_.parameters.gains[n])
            return false;
    return true;
}

double Manual::regulationError(unsigned n) const
{
    if (n>=3 || !enabled_ || !labViewOwner_ || !armed_ || !regulation_.id || !regulation_.sampled ||
        !statusFresh() || nowMs()-regulation_.earliest>=visc::leaseMs || !(regulationMask()&(1<<n))) return NAN;
    return regulation_.error[n];
}

void Manual::receiveRegulation(const visc::Fields& f,uint32_t received)
{
    uint32_t id, sample;
    if (!enabled_ || !labViewOwner_ || !armed_ || !regulation_.id || !f.number(1,id) || id!=regulation_.id ||
        f.small(2,7)!=regulationMask() || !f.number(3,sample) || !statusFresh() ||
        int32_t(received-regulation_.confirmed)<0 || (regulation_.sampled && int32_t(sample-regulation_.sample)<=0)) return;
    const auto& clock=measurement_.clock;
    const uint32_t earliest=clock.sent+(sample-clock.peer);
    if (!clock.known || nowMs()-clock.received>=visc::leaseMs || int32_t(earliest-startedAt_)<0 ||
        int32_t(received-earliest)<0 ||
        int32_t(nowMs()-earliest)>=int32_t(visc::leaseMs)) return;
    double errors[3]{};
    for (unsigned n=0;n<3;++n) {
        const char* s=f.item[4+n];
        if (!(regulationMask()&(1<<n))) { if (strcmp(s,"-")) return; continue; }
        const char* end=s+strlen(s);
        float value;
        const auto parsed=std::from_chars(s,end,value);
        if (parsed.ec!=std::errc{} || parsed.ptr!=end || !std::isfinite(value)) return;
        errors[n]=value;
    }
    std::memcpy(regulation_.error,errors,sizeof(errors));
    regulation_.sample=sample; regulation_.earliest=earliest; regulation_.sampled=true;
}

bool Manual::regulate(const visc::PidParameters& p)
{
    if (!enabled_ || !labViewOwner_ || !armed_ || state_!=State::IDLE || remoteStopUnconfirmed_ ||
        !statusFresh() || applied_.known!=7 || !p.valid() || (!regulating() && applied_.mask)) return false;
    const bool preset=!p.mask() && !applied_.mask;
    if (applied_.state!=visc::Off && applied_.state!=visc::Motors && !(preset && applied_.state==visc::Liquid))
        return false;
    if (!preset && applied_.flags) return false;
    onRelease();
    faultReason_=nullptr;
    action_=Action::REGULATE; result_={action_,Error::NONE,false}; state_=State::BUSY;
    bluetoothPending_=remoteStopUnconfirmed_=true; remoteStopped_=false;
    regulation_={}; regulation_.parameters=p;
    visc::Command command;
    command.state=preset ? applied_.state : visc::Motors;
    command.spindle=preset ? applied_.spindle : 3;
    command.mask=p.mask();
    if (transmit(command,false,&p)) return true;
    fail(Error::SEND_FAILED,false);
    return false;
}

bool Manual::transmit(const visc::Command& command,bool arm,const visc::PidParameters* pid)
{
    if (!session_ || !ready_ || lastTransaction_==UINT32_MAX) {
        if (session_) bluetooth_->disconnect();
        return false;
    }
    replacedProcedure_=operationSession_==session_ && requested_.mask && procedureState(requested_.state)
        ? lastTransaction_ : 0;
    replacedProcedureAt_=startedAt_;
    requested_=command;
    if (!arm && !pid && command.stop()) regulation_={};
    switch (command.state) {
    case visc::Air: expectedFlags_=visc::Rotation|visc::Sample; break;
    case visc::Measure: expectedFlags_=visc::Rotation|visc::Sample|visc::K|visc::M|visc::Dac; break;
    case visc::Liquid:
        expectedFlags_=visc::K;
        if (command.mask) expectedFlags_|=visc::Rotation|visc::Sample;
        else if (action_==Action::CAL_LIQUID) expectedFlags_|=visc::LiquidHeld;
        break;
    case visc::Motors: expectedFlags_=applied_.flags&(visc::K|visc::LiquidHeld); break;
    default: expectedFlags_=0; break;
    }
    timeoutMs_=procedureState(command.state) && command.mask ? visc::startupMs+visc::leaseMs : visc::stopMs;
    char line[visc::maxLine+1];
    const unsigned e=session_, id=++lastTransaction_;
    if (pid) {
        expectedFlags_=!pid->mask() && !applied_.mask ? applied_.flags : 0;
        timeoutMs_=pid->mask() ? visc::startupMs+visc::leaseMs : visc::stopMs;
        const int length=snprintf(line,sizeof(line),"PID=%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d",e,id,
            double(pid->target[0]),double(pid->target[1]),double(pid->target[2]),
            double(pid->gains[0]),double(pid->gains[1]),double(pid->gains[2]),pid->mask());
        if (length<=0 || size_t(length)>=sizeof(line)) return false;
    }
    else if (arm) snprintf(line,sizeof(line),labViewOwner_ ? "LVARM=%u,%u" : "ARM=%u,%u",e,id);
    else snprintf(line,sizeof(line),"CMD=%u,%u,%d,%d,%d,%d,%d,0,0",e,id,
        command.state,command.mask&1,(command.mask>>1)&1,(command.mask>>2)&1,command.spindle);
    timing_=false;
    startedAt_=nowMs(); operationSession_=session_; acknowledged_=false;
    if (bluetooth_->send(line,session_,!arm && !pid && command.stop())) return true;
    bluetooth_->disconnect(); return false;
}

bool Manual::start(Action a)
{
    if (!available(a)) {
        if (a==Action::CAL_AIR || a==Action::CAL_LIQUID || a==Action::MEASURE ||
            (a>=Action::MEASURE1 && a<=Action::MEASURE3)) {
            procedureRejection_=!statusFresh() ? "NOT CONNECTED" :
                busy() || stopping_ || !enabled_ || remoteStopUnconfirmed_ ? "OPERATION BUSY" :
                !armed_ ? "NOT ARMED - press ARM" :
                !selection_ || (a>=Action::MEASURE1 && a<=Action::MEASURE3 && a!=measureAction(selection_)) ? "SELECT SPINDLE" :
                !(applied_.flags&visc::K) ? "CAL AIR REQUIRED" :
                liquidReady_ ? "LIQUID READY - press MEASURE" : "CAL LIQUID REQUIRED";
            rejectionAt_=nowMs();
        }
        rejection_=(a==Action::LEFT || a==Action::RIGHT || a==Action::WASH || a==Action::DRY) ?
            Error::ARDUINO_UNAVAILABLE : Error::NOT_READY;
        return false;
    }
    procedureRejection_=faultReason_=nullptr;
    onRelease(); action_=a; result_={a,Error::NONE,false};
    rejection_=Error::NONE; state_=State::BUSY; remoteStopped_=false;
    visc::Command cmd;
    if (motorSwitch(a)) {
        const unsigned n=motorNumber(a),bit=1u<<(n-1);
        cmd.state=visc::Motors;
        cmd.mask=a==motorAction(n,true) ? applied_.mask|bit : applied_.mask&~bit;
        if (applied_.flags&visc::K) cmd.spindle=applied_.spindle;
    } else if (a!=Action::ARM && a!=Action::OFF) {
        cmd.state=a==Action::CAL_AIR || a==Action::CALIBRATE ? visc::Air :
                  a==Action::CAL_LIQUID ? visc::Liquid : visc::Measure;
        cmd.spindle=selection_-1;
        cmd.mask=1<<cmd.spindle;
    }
    bluetoothPending_=remoteStopUnconfirmed_=true;
    if (cmd.state==visc::Measure) {
        const auto clock=measurement_.clock;
        measurement_={};
        measurement_.clock=clock;
        measurement_.phase=Measurement::WaitingEvidence;
        measurement_.epoch=session_; measurement_.operation=lastTransaction_+1; measurement_.spindle=selection_;
    }
    if (transmit(cmd,a==Action::ARM)) {
        if (cmd.state==visc::Air)
            ESP_LOGI("Viscometer","CAL_AIR_ACCEPTED epoch=%u id=%u spindle=%u mask=%d",unsigned(session_),unsigned(lastTransaction_),selection_,cmd.mask);
        return true;
    }
    fail(Error::SEND_FAILED,false); rejection_=Error::SEND_FAILED; return false;
}

void Manual::windowStarted()
{
    char line[48];
    snprintf(line,sizeof(line),"WINDOW=%u,%u,%d",unsigned(session_),unsigned(lastTransaction_),requested_.state);
    ESP_LOGI("Viscometer","%s",line);
    if (!bluetooth_->send(line,session_)) {
        bluetooth_->disconnect();
        fail(Error::LINK_LOST,false);
    }
}

void Manual::updateBluetooth()
{
    if (!bluetoothPending_ && !stopping_) return;
    const uint32_t age=nowMs()-startedAt_;
    const bool expired=(!acknowledged_ && age>=visc::ackMs) ||
        (!timing_ && measurement_.phase!=Measurement::Collecting && age>=timeoutMs_);
    if (operationSession_!=bluetooth_->session() || expired) {
        ESP_LOGW("Viscometer","%s epoch=%u id=%u state=%d ack=%d age_ms=%u stopping=%d",
                 operationSession_!=bluetooth_->session() ? "SESSION_CHANGED" : "COMMAND_TIMEOUT",
                 unsigned(operationSession_),unsigned(lastTransaction_),requested_.state,int(acknowledged_),
                 unsigned(age),int(stopping_));
        if (stopping_) {
            stopping_=false; fail(Error::STOP_UNCONFIRMED,false);
            bluetooth_->disconnect();
        } else if (operationSession_==bluetooth_->session() && procedureState(requested_.state)) {
            if (!requested_.mask) abortProcedure(acknowledged_ ? Error::OPERATION_TIMEOUT : Error::ACK_TIMEOUT,"MOTOR STOP TIMEOUT");
            else if (!acknowledged_) abortProcedure(Error::ACK_TIMEOUT,"START ACK TIMEOUT");
            else if (measurement_.phase==Measurement::WaitingSample) abortProcedure(Error::ACQUISITION_FAILED,"NO VALID VISCOSITY");
            else abortProcedure(Error::ROTATION_FAILED,"START EVIDENCE TIMEOUT");
        } else fail(acknowledged_ ? Error::OPERATION_TIMEOUT : Error::ACK_TIMEOUT);
    }
}

void Manual::onBluetoothMessage(const BluetoothMessage& msg)
{
    visc::Fields f; uint32_t epoch,id;
    if (!session_ || msg.session!=session_ || session_!=bluetooth_->session() ||
        nowMs()-msg.receivedMs>=visc::leaseMs || !f.parse(msg.text)) return;
    if (f.is("READY",2)) {
        if (f.small(0,visc::protocolVersion)==visc::protocolVersion && f.number(1,epoch) && epoch==session_ && !ready_) {
            ESP_LOGI("Viscometer","READY epoch=%u negotiation_ms=%u",unsigned(session_),unsigned(nowMs()-pongAt_));
            ready_=true; motorsAt_=pongAt_=msg.receivedMs; pingAt_=nowMs()-visc::heartbeatMs;
        }
        return;
    }
    if (!ready_ || !f.number(0,epoch) || epoch!=session_) return;
    if (f.is("PONG",3) || f.is("PONG",2)) {
        uint32_t peer=0;
        if (f.count==3 && !f.number(2,peer)) return;
        if (f.number(1,id) && id>pong_ && id<=ping_ && ping_-id<pingSlots) {
            // More than one PING can be in flight. Bound age using this PING's original send time.
            const uint32_t sent=pingSent_[id % pingSlots];
            if (msg.receivedMs-sent>=visc::leaseMs || nowMs()-sent>=visc::leaseMs) return;
            pong_=id; pongAt_=msg.receivedMs;
            if (f.count==3) measurement_.clock={peer,sent,pongAt_,true};
        }
        return;
    }
    if (f.is("REG",7)) { receiveRegulation(f,msg.receivedMs); return; }
    if (regulation_.id && f.is("ERR",3) && f.number(1,id) && id==regulation_.id &&
        int32_t(msg.receivedMs-regulation_.confirmed)>=0) {
        faultReason_=pidFailure(f.item[2]);
        fail(Error::REMOTE_FAILED);
        return;
    }
    visc::Evidence e;
    if (f.is("STATUS",7)) {
        const int armed=f.small(1,1);
        if (armed<0 || !visc::evidence(f,2,e)) return;
        if (haveStatus_ && int32_t(msg.receivedMs-motorsAt_)<0) return;
        const bool measuring=measurement_.phase==Measurement::Collecting || measurement_.phase==Measurement::WaitingSample;
        const bool outputs=armed && e.state==requested_.state && e.known==7 &&
            e.mask==requested_.mask && e.spindle==requested_.spindle;
        // During spin-up only judge the electrical levels once the peer reports this stage.
        if (bluetoothPending_ && acknowledged_ && requested_.mask && procedureState(requested_.state) &&
            e.state==requested_.state && !outputs) {
            abortProcedure(Error::ROTATION_FAILED,"MOTOR STATE INVALID");
            return;
        }
        if (timing_ || measuring) {
            if (!outputs || !(e.flags&visc::Rotation)) {
                abortProcedure(Error::ROTATION_FAILED,outputs ? "ROTATION LOST" : "MOTOR STATE INVALID");
                return;
            }
            if (e.flags!=expectedFlags_) {
                abortProcedure(Error::ACQUISITION_FAILED,"ACQUISITION FAILED");
                return;
            }
        }
        if (armed_ && !bluetoothPending_ && !stopping_ &&
            (!armed || applied_.state!=e.state || applied_.known!=e.known || applied_.mask!=e.mask ||
             applied_.spindle!=e.spindle || applied_.flags!=e.flags)) {
            // An unsolicited state change cannot supply the next full-state command.
            remoteStopUnconfirmed_=true;
            fail(Error::REMOTE_FAILED);
            return;
        }
        haveStatus_=true; motorsAt_=msg.receivedMs;
        if (!armed) { armed_=false; liquidReady_=false; }
        applied_=e; // Publish checked GPIO levels, including spin-up and coast-down.
        if (recovering_ && !stopping_ && !armed && e.known==7 && e.mask==0 && e.state==visc::Off && e.spindle==3 && !e.flags)
            cancelRemote(true);
        return;
    }
    int adcError=0;
    const bool hasAdcReason=visc::adcError(f,adcError);
    const char* rotationReason=f.is("ERR",3) ? rotationFailure(f.item[2]) : nullptr;
    if ((rotationReason || hasAdcReason || (f.is("ERR",3) && !strcmp(f.item[2],"ACQUISITION"))) &&
        operationSession_==session_ && f.number(1,id) && id) {
        const bool current=!stopping_ && id==lastTransaction_ && int32_t(msg.receivedMs-startedAt_)>=0 &&
            requested_.state>=visc::Air && requested_.state<=visc::Measure &&
            bluetoothPending_;
        // Our next TX can cross the peer's failure of the previous acquisition.
        const bool previous=id==replacedProcedure_ && int32_t(msg.receivedMs-replacedProcedureAt_)>=0;
        const bool advancing=previous && bluetoothPending_ && !acknowledged_ &&
            (requested_.state==visc::Liquid || requested_.state==visc::Measure);
        const bool closing=previous && stopping_ && busy() && measurement_.phase==Measurement::CheckingOff &&
            measurement_.epoch==session_ && measurement_.operation==id;
        if (current || advancing || closing) {
            if (hasAdcReason)
                ESP_LOGW("Viscometer","ACQUISITION FAILED epoch=%u id=%u adc=%s err=%d; checking OFF",
                         unsigned(session_),unsigned(id),f.item[3],adcError);
            else ESP_LOGW("Viscometer","%s epoch=%u id=%u; checking OFF",f.item[2],unsigned(session_),unsigned(id));
            abortProcedure(rotationReason ? Error::ROTATION_FAILED : Error::ACQUISITION_FAILED,
                           rotationReason ? rotationReason : "ACQUISITION FAILED");
            return;
        }
    }
    if ((!bluetoothPending_ && !stopping_) || !f.number(1,id) || id!=lastTransaction_ ||
        msg.session!=operationSession_ || int32_t(msg.receivedMs-startedAt_)<0) return;
    updateBluetooth();
    if ((!bluetoothPending_ && !stopping_) || id!=lastTransaction_) return;
    if (f.is("ACK",2)) { acknowledged_=true; return; }
    if (f.is("ERR",3)) {
        ESP_LOGW("Viscometer","ERR epoch=%u id=%u reason=%s",unsigned(epoch),unsigned(id),f.item[2]);
        if (stopping_) { stopping_=false; fail(Error::STOP_UNCONFIRMED,false); bluetooth_->disconnect(); }
        else if (procedureState(requested_.state)) abortProcedure(Error::REMOTE_FAILED,"INSTRUMENT FAILED");
        else {
            if (action_==Action::REGULATE) faultReason_=pidFailure(f.item[2]);
            fail(Error::REMOTE_FAILED);
        }
        return;
    }
    if (!acknowledged_ || !f.is("DONE",7) || !visc::evidence(f,2,e)) return;
    // A duplicate DONE cannot restart an acquisition window.
    if (timing_ || measurement_.phase==Measurement::WaitingSample || measurement_.phase==Measurement::Collecting) return;
    const bool outputs=e.known==7 && e.state==requested_.state && e.mask==requested_.mask && e.spindle==requested_.spindle;
    if (!outputs || e.flags!=expectedFlags_ || (procedureState(requested_.state) && !armed_)) {
        if (!stopping_ && procedureState(requested_.state)) {
            if (!outputs || !armed_) abortProcedure(Error::ROTATION_FAILED,"MOTOR STATE INVALID");
            else if (requested_.mask && !(e.flags&visc::Rotation)) abortProcedure(Error::ROTATION_FAILED,"RPM NOT VERIFIED");
            else abortProcedure(Error::ACQUISITION_FAILED,"REFERENCE NOT VERIFIED");
        }
        return;
    }
    applied_=e; haveStatus_=true; motorsAt_=msg.receivedMs;
    if (stopping_) {
        stopping_=false; remoteStopUnconfirmed_=false; remoteStopped_=true; armed_=liquidReady_=false;
        if (measurement_.phase==Measurement::CheckingOff) {
            const bool valid=std::isfinite(measurement_.mean);
            measurement_.phase=valid ? Measurement::Complete : Measurement::Invalid;
            if (busy()) {
                result_.error=valid ? Error::NONE : Error::MEASUREMENT_INVALID;
                finish();
            }
        }
        if (busy() && result_.error!=Error::NONE) finish();
        if (recovering_) {
            recovering_=false;
            if (reset() && setEnabled(true)) ESP_LOGI("Viscometer","Recovered epoch=%u OFF checked, DISARMED",unsigned(session_));
        }
        return;
    }
    if (action_==Action::REGULATE) {
        if (e.mask) { regulation_.id=id; regulation_.confirmed=msg.receivedMs; }
    } else if (action_==Action::ARM) armed_=true;
    else if (e.state==visc::Off) { armed_=liquidReady_=false; remoteStopped_=true; }
    else if ((e.state==visc::Air || e.state==visc::Liquid) && e.mask) {
        acquiredAt_=msg.receivedMs; timing_=true;
        ESP_LOGI("Viscometer","CAL_%s_TIMER_STARTED epoch=%u id=%u spindle=%d",
                 e.state==visc::Air ? "AIR" : "LIQUID",unsigned(epoch),unsigned(id),e.spindle+1);
        windowStarted();
        return;
    } else if (e.state==visc::Liquid) {
        liquidReady_=(e.flags&visc::LiquidHeld)!=0;
        ESP_LOGI("Viscometer","%s epoch=%u id=%u spindle=%d motors=OFF",
                 liquidReady_ ? "LIQUID_READY" : "CAL_AIR_COMPLETE",unsigned(epoch),unsigned(id),e.spindle+1);
    } else if (e.state==visc::Measure) {
        if (measurement_.phase==Measurement::WaitingEvidence) {
            measurement_.phase=Measurement::WaitingSample;
            startedAt_=msg.receivedMs; timeoutMs_=visc::leaseMs;
        }
        return;
    }
    remoteStopUnconfirmed_=false; finish();
}

void Manual::stop(bool requestRemoteOff, bool correlated)
{
    if (measurement_.unfinished()) measurement_.interrupt();
    timing_=recovering_=false;
    onRelease();
    if (requestRemoteOff) remoteStopUnconfirmed_ = true;
    if (correlated && stopping_ && !taggedStop_) stopping_ = false;
    cancelRemote(correlated);
    enabled_ = false;
    if (busy() || (state_ == State::IDLE && remoteStopUnconfirmed_)) {
        result_.error = Error::CANCELLED;
        result_.complete = true;
        state_ = remoteStopUnconfirmed_ ? State::ERROR : State::IDLE;
    }
    action_ = Action::NONE;
}

bool Manual::reset()
{
    if (enabled_ || !bluetooth_ || remoteStopUnconfirmed_ || stopping_) {
        rejection_ = Error::NOT_READY;
        return false;
    }
    onRelease();
    result_ = {};
    rejection_ = Error::NONE;
    action_ = Action::NONE;
    state_ = State::IDLE;
    return true;
}

void Manual::stopMotors()
{
    if (nemaX_) nemaX_->stop();
    if (nemaY_) nemaY_->stop();
}

void Manual::cancelRemote(bool)
{
    if ((!bluetoothPending_ && !remoteStopUnconfirmed_ && !armed_ && !motorRunning()) || stopping_) return;
    regulation_={};
    taggedStop_=true; armed_=liquidReady_=false;
    remoteStopUnconfirmed_=true; remoteStopped_=bluetoothPending_=false;
    stopping_=transmit({},false);
}

void Manual::abortProcedure(Error error,const char* reason)
{
    onRelease();
    if (measurement_.phase==Measurement::CheckingOff) measurement_.invalidate();
    else measurement_.interrupt();
    timing_=false; faultReason_=reason;
    result_.error=error; result_.complete=false;
    state_=State::BUSY;
    cancelRemote(true);
    if (!stopping_) fail(Error::STOP_UNCONFIRMED,false);
}

void Manual::fail(Error error,bool cancel)
{
    measurement_.interrupt();
    regulation_={};
    timing_=false;
    onRelease();
    if (cancel) cancelRemote(true);
    bluetoothPending_=armed_=liquidReady_=false;
    enabled_=false; result_.error=error; result_.complete=true;
    action_=Action::NONE; state_=State::ERROR;
}

void Manual::finish()
{
    onRelease();
    result_.complete = true;
    bluetoothPending_ = false;
    action_ = Action::NONE;
    state_ = State::IDLE;
}

uint32_t Manual::nowMs() { return uint32_t(esp_timer_get_time() / 1000); }
