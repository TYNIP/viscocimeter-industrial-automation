#pragma once

#include <cstdint>
#include "../../../../visc-main-esp/src/Communication/ViscProtocol.h"
#include "../../../../visc-main-esp/src/Communication/PidParameters.h"
#include "Measurement.h"
#include "SimpleNema.h"
#include "SimpleBluetooth.h"

class Manual{
public:
    enum class Action : uint8_t {
        NONE, LEFT, RIGHT, CAL_AIR, CAL_LIQUID, MEASURE, WASH, DRY, OFF,
        MOTOR1ON, MOTOR1OFF, MOTOR2ON, MOTOR2OFF, MOTOR3ON, MOTOR3OFF,
        CALIBRATE, MEASURE1, MEASURE2, MEASURE3, ARM, REGULATE
    };
    enum MotorState : int8_t { PENDING = -3, UNKNOWN = -2, UNAVAILABLE = -1, MOTOR_OFF = 0, MOTOR_ON = 1 };
    static Action motorAction(unsigned motor, bool on);
    static Action measureAction(unsigned motor);
    enum class State : uint8_t { IDLE, BUSY, ERROR };
    enum class Error : uint8_t {
        NONE, NOT_READY, NOT_CONFIGURED, INVALID_ACTION, ARDUINO_UNAVAILABLE,
        LINK_LOST, SEND_FAILED, ACK_TIMEOUT, OPERATION_TIMEOUT,
        REMOTE_FAILED, CANCELLED, STOP_UNCONFIRMED, RECONNECT_REQUIRED, MEASUREMENT_INVALID, ACQUISITION_FAILED, ROTATION_FAILED
    };
    struct Result {
        Action action = Action::NONE;
        Error error = Error::NONE;
        bool complete = false;
        bool softwareOnly = false;
    };

    void serviceLink(bool recoverOnPage=false);
    bool selectSpindle(unsigned oneBased);
    int measurementSource() const;
    visc::State activeAcquisition(uint32_t& elapsedMs) const;
    const char* instrumentStatus() const;
    bool armed() const { return armed_; }
    unsigned selectedSpindle() const { return selection_; }
    bool liquidReady() const { return liquidReady_; }
    Measurement& measurement() { return measurement_; }
    bool setup(SimpleNEMA& x, SimpleNEMA& y, SimpleBluetooth& bluetooth);
    // Deshabilitar ante perdida Nextion/cambio de modo. Bluetooth se supervisa aqui.
    bool setEnabled(bool enabled, bool labViewOwner=false);
    bool enableAutomaticProcedures();
    bool joystickAvailable() const;
    bool newerJoystickEvidence(uint32_t stamp) const { return int32_t(stamp-joystickFloor_)>0 &&
        (!joystickActive_ || int32_t(stamp-joystickAt_)>0); }
    void update();
    void onJoystick(int x, int y);
    // Con eventos en cola usar receivedMs original; dos argumentos solo para muestras frescas.
    void onJoystick(int x, int y, uint32_t receivedMs);
    void onRelease();
    bool start(Action action);
    bool regulate(const visc::PidParameters& request);
    const char* regulationFault() const { return result_.action==Action::REGULATE ? faultReason_ : nullptr; }
    bool regulating() const { return regulation_.id || action_==Action::REGULATE; }
    bool regulationMatches(const visc::PidParameters& request) const;
    bool regulationSamplePending() const { return regulation_.id && !regulation_.sampled; }
    int regulationMask() const { return regulation_.parameters.mask(); }
    double regulationError(unsigned index) const;
    bool available(Action action);
    void onBluetoothMessage(const BluetoothMessage& message);
    MotorState motorState(unsigned motor) const;
    MotorState motorControlState(unsigned motor) const;
    bool softwareMotor(unsigned motor) const;
    bool motorRunning() const;
    void stop(bool requestRemoteOff = false, bool correlated = false);
    bool reset();

    bool busy() const { return state_ == State::BUSY; }
    State state() const { return state_; }
    Action currentAction() const { return action_; }
    const Result& result() const { return result_; }
    Error rejection() const { return rejection_; }
    bool acknowledged() const { return acknowledged_; }
    bool remoteStopped() const { return remoteStopped_; }
    bool remoteStoppedIn(uint32_t session) const { return session && remoteStopped_ && operationSession_ == session; }
    bool remoteStopUnconfirmed() const { return remoteStopUnconfirmed_; }
    bool stopping() const { return stopping_; }
    bool stopUsesTransaction() const { return taggedStop_; }

private:
    void updateBluetooth();
    void windowStarted();
    void abortProcedure(Error error,const char* reason);
    bool transmit(const visc::Command&, bool arm = false, const visc::PidParameters* pid = nullptr);
    void receiveRegulation(const visc::Fields&, uint32_t received);
    bool statusFresh() const;
    void stopMotors();
    void cancelRemote(bool correlated = false);
    void fail(Error error, bool cancel = true);
    void finish();
    static uint32_t nowMs();

    SimpleNEMA* nemaX_ = nullptr;
    SimpleNEMA* nemaY_ = nullptr;
    SimpleBluetooth* bluetooth_ = nullptr;
    bool enabled_ = false, joystickActive_ = false, labViewOwner_ = false;
    bool bluetoothPending_ = false, remoteStopUnconfirmed_ = false, remoteStopped_ = false;
    bool acknowledged_ = false;
    Action action_ = Action::NONE;
    State state_ = State::IDLE;
    Result result_;
    Error rejection_ = Error::NONE;
    uint32_t enabledSession_ = 0, operationSession_ = 0;
    uint32_t session_ = 0, ping_ = 0, pong_ = 0, pingAt_ = 0, pongAt_ = 0, motorsAt_ = 0;
    static constexpr unsigned pingSlots = (visc::leaseMs + visc::heartbeatMs - 1) / visc::heartbeatMs;
    uint32_t pingSent_[pingSlots]{};
    uint32_t lastTransaction_ = 0, replacedProcedure_ = 0, replacedProcedureAt_ = 0;
    Measurement measurement_{};
    struct {
        visc::PidParameters parameters{};
        uint32_t id=0, confirmed=0, sample=0, earliest=0;
        bool sampled=false;
        double error[3]{};
    } regulation_;
    visc::Evidence applied_{};
    visc::Command requested_{};
    unsigned selection_ = 0;
    bool ready_ = false, armed_ = false, haveStatus_ = false, liquidReady_ = false;
    bool stopping_ = false, taggedStop_ = false;
    uint32_t startedAt_ = 0, joystickAt_ = 0, joystickFloor_ = 0;
    uint32_t lastUpdate_ = 0, stopAt_ = 0, ackAt_ = 0;
    uint32_t timeoutMs_ = 0;
    static constexpr uint32_t acquisitionMs = 10000;
    uint32_t acquiredAt_=0;
    bool timing_=false, recovering_=false;
    int expectedFlags_=0;
    const char* faultReason_=nullptr;
    const char* procedureRejection_=nullptr;
    uint32_t rejectionAt_=0;
    mutable char progress_[48]{};
};
