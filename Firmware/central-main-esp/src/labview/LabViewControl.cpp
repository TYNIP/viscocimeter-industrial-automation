#include "LabViewControl.h"
#include <labview/LabViewSerial.h>
#include "process/manual/Manual.h"
#include "system/LiveData.h"
#include "ChannelRadio.h"
#include "../../../iot-extension-esp32/src/IoT/ExtensionSignals.h"
#include <cmath>
#include <cstring>

namespace labview {
namespace {
using Pin = extension::Output;
enum class Stage { Waiting, Arming, Active, Parking, Sequencing };
enum class Io { None, Arm, Fan, Pump, Stop };
struct Session {
    Stage stage{};
    uint32_t bluetooth{}, generation{};
    int64_t lastFrame{};
    int lastState{};
    bool instrumentOwned{}, extensionOwned{}, pumpHigh{};
    Io pending{};
    uint32_t id{};
    bool high{}, ack{};
    int64_t issued{};
    const char* rejection{};
    const char* text = "WAITING FOR LABVIEW";
} session;

bool neutral(const Input& in)
{
    return !in.state && !in.motor[0] && !in.motor[1] && !in.motor[2] && !in.fan && !in.pump &&
           !in.right && !in.left && !in.up && !in.down;
}

bool issue(channel::Radio& io, Io command, bool high, int64_t now)
{
    auto& s = session;
    s.id = command == Io::Arm ? io.clearExtensionStop() : command == Io::Stop ? io.stopExtension() :
           io.setExtensionOutput(command == Io::Fan ? Pin::Fan : Pin::Pump, high);
    if (!s.id) return false;
    s.extensionOwned = true;
    s.pending = command;
    s.issued = now;
    s.ack = false;
    s.high = high;
    return true;
}

bool ioConfirmed(channel::Radio& io, int64_t now)
{
    auto& s = session;
    if (s.pending == Io::None) return true;
    uint32_t id{};
    channel::ExtensionResult result{};
    if (io.readExtensionResult(id,result) && id == s.id) {
        if (result != channel::ExtensionResult::Ok) return false;
        s.ack = true;
    }
    const auto actual = (s.pending == Io::Arm || s.pending == Io::Stop) ? io.extensionStopped() :
           io.getExtensionOutput(s.pending == Io::Fan ? Pin::Fan : Pin::Pump);
    if (s.ack && actual.valid && actual.receivedAt >= s.issued && actual.high == s.high) {
        s.pending = Io::None;
        return true;
    }
    return now - s.issued < ARDUINO_PANEL_CONFIRM_US;
}

Output snapshot(const Manual& instrument, const channel::Radio& io, const LiveData& live,
                const ColorData& color, const uint8_t (&sections)[3], bool visionFresh, int64_t now)
{
    Output out{};
    const unsigned spindle = instrument.selectedSpindle();
    if (spindle) out.spindle = int(spindle)-1;
    out.temperature = live.temperatureC();
    LiveData::Data data;
    if (live.getData(data)) {
        if (data.valid && std::isfinite(data.viscosity)) out.viscosity = int(std::lround(data.viscosity));
        for (unsigned i=0; i<3; ++i) out.rpm[i] = data.rpm[i];
    }
    for (unsigned i=0; i<3; ++i) {
        out.error[i]=instrument.regulationError(i);
        const auto actual = instrument.motorState(i+1);
        if (actual == Manual::MOTOR_OFF || actual == Manual::MOTOR_ON) out.motor[i] = int(actual);
        if (visionFresh && sections[2-i] <= 2) out.storage[i] = sections[2-i];
    }
    const auto fan = io.getExtensionOutput(Pin::Fan), pump = io.getExtensionOutput(Pin::Pump);
    if (fan.valid) out.fan = fan.high;
    if (pump.valid) out.pump = pump.high;
    if (color.valid && color.updatedAtUs > 0 && now >= color.updatedAtUs && now-color.updatedAtUs < COLOR_FRESHNESS_US) {
        out.rgb[0]=color.red; out.rgb[1]=color.green; out.rgb[2]=color.blue;
    }
    return out;
}
}

bool begin() { session={}; return open(); }
void end(const char* reason) { close(reason); session={}; }
const char* status() { return session.text; }
bool ownsInstrument() { return session.instrumentOwned; }
bool ownsExtension() { return session.extensionOwned; }

const char* update(Manual& instrument, channel::Radio& io, LiveData& live, const ColorData& color,
                   const uint8_t (&sections)[3], bool visionFresh, uint32_t btSession, int64_t now,
                   Automatic& automatic, const Automatic::Inputs& machine)
{
    auto& s = session;
    // This fence precedes UART reads. Bytes queued during a stalled loop cannot renew motion.
    if (s.stage == Stage::Waiting && s.lastFrame && now-s.lastFrame >= JOYSTICK_TIMEOUT_MS * 1000LL) {
        s.lastFrame=0;
        s.text=s.rejection ? s.rejection : "WAITING FOR LABVIEW";
    }
    if (s.stage != Stage::Waiting) {
        if (now - s.lastFrame >= JOYSTICK_TIMEOUT_MS * 1000LL) return "COMMUNICATION LOST";
        if (!btSession || btSession != s.bluetooth || !io.extensionConnected() ||
            io.extensionGeneration() != s.generation || io.extensionEmergencyLatched()) return "SUBSYSTEM LOST";
        if (s.stage==Stage::Sequencing && automatic.owner()!=Automatic::Owner::LabView)
            return automatic.status();
        if (s.stage!=Stage::Parking && instrument.state()==Manual::State::ERROR) {
            if (s.stage==Stage::Sequencing) return "INSTRUMENT FAULT";
            const char* cause=instrument.regulationFault();
            if (!cause || (std::strcmp(cause,"PID_UNAVAILABLE") && std::strcmp(cause,"PID_RANGE")))
                return cause ? cause : "SUBSYSTEM LOST";
            s.stage=Stage::Parking;
            s.rejection=s.text=cause;
            instrument.stop(true,true);
            if (!issue(io,Io::Stop,true,now)) return "IoT STOP UNCONFIRMED";
        }
        if (!ioConfirmed(io, now)) return "IoT request unconfirmed";
    }

    Input in{};
    const Rx rx = receive(in);
    if (rx == Rx::Fault) return "USB SERIAL FAULT";
    if (rx == Rx::Invalid) {
        if (s.stage != Stage::Waiting) return "INVALID COMMAND - STOPPED";
        s.text="INVALID COMMAND";
        return nullptr;
    }
    if (rx != Rx::Frame) return nullptr;
    const int64_t evidence = receivedAtUs();
    if (evidence < 0 || now-evidence >= JOYSTICK_TIMEOUT_MS * 1000LL) return "STALE USB COMMAND";
    if (!reply(snapshot(instrument,io,live,color,sections,visionFresh,now))) return "USB TRANSMIT FAULT";

    if (const char* reason=in.mode ? nullptr : regulationRejection(in)) {
        if (s.stage!=Stage::Waiting) return reason;
        s.text=reason;
        return nullptr;
    }
    const auto stopped = io.extensionStopped();
    const auto fan = io.getExtensionOutput(Pin::Fan), pump = io.getExtensionOutput(Pin::Pump);
    const int motors = in.motor[0] | (in.motor[1]<<1) | (in.motor[2]<<2);
    const bool direction = in.right || in.left || in.up || in.down;
    // Preserve the Manual exclusion between IoT outputs and motion/procedures.
    const bool conflict = (in.state && motors && motors != (1<<in.spindle)) ||
                          ((in.state || motors) && direction) || ((in.fan || in.pump) && (direction || motors || in.state));
    if (conflict && !in.mode) {
        if (s.stage != Stage::Waiting) return "CONFLICTING REQUEST - STOPPED";
        s.text="CONFLICTING REQUEST";
        return nullptr;
    }
    s.lastFrame=evidence;
    // Check both remote OFF reports before transferring ownership away from USB Manual.
    // Keep the VISA session open to report measured states through checked shutdown.
    if (s.stage==Stage::Parking) {
        if (s.pending!=Io::None || instrument.stopping()) return nullptr;
        if (!instrument.remoteStoppedIn(btSession) || !instrument.reset() || !instrument.setEnabled(true,true))
            return "OFF UNCONFIRMED";
        const char* reason=s.rejection;
        s={};
        s.rejection=reason;
        s.text=reason ? reason : "STOPPED - SEND NEUTRAL";
        discard();
        return nullptr;
    }
    if (s.stage == Stage::Sequencing) {
        // The global STOP path also cancels X/Y, the PLC transaction and any active pump.
        if (!in.mode) return "AUTOMATIC EXIT - STOPPED";
        const bool accepted = automatic.usbFrame(in.manual, in.automatic, in.cycle);
        s.text = accepted ? automatic.status() : "AUTOMATIC REQUEST REJECTED";
        return nullptr;
    }
    if ((in.mode && s.stage!=Stage::Waiting) || (s.lastState && !in.state)) {
        s.stage=Stage::Parking;
        s.text="CHECKING OFF";
        instrument.stop(true,true);
        if (!issue(io,Io::Stop,true,now)) return "IoT STOP UNCONFIRMED";
        return nullptr;
    }
    if (in.mode) {
        if (!neutral(in) || in.manual || in.automatic) {
            s.text = "AUTOMATIC - SEND NEUTRAL";
            return nullptr;
        }
        if (!btSession || !automatic.begin(Automatic::Owner::LabView, machine)) {
            s.text = btSession ? automatic.status() : "WAITING FOR BLUETOOTH";
            return nullptr;
        }
        s.bluetooth = btSession;
        s.generation = io.extensionGeneration();
        s.stage = Stage::Sequencing;
        // Entry consumes the neutral frame. A subsequent rising edge is the first request.
        automatic.usbFrame(false, false, in.cycle);
        s.text = automatic.status();
        return nullptr;
    }
    if (s.stage == Stage::Waiting) {
        s.text=s.rejection ? s.rejection : "CONNECTED - SEND NEUTRAL";
        if (!neutral(in)) return nullptr;
        bool outputsOff=true;
        for (unsigned n=0; n<extension::outputCount; ++n) {
            const auto output=io.getExtensionOutput(Pin(n));
            if (!output.valid || output.high) { outputsOff=false; break; }
        }
        if (!btSession || !io.extensionConnected() || io.extensionEmergencyLatched() || !stopped.valid ||
            !outputsOff || !instrument.available(Manual::Action::ARM)) {
            s.text="WAITING FOR SAFE SUBSYSTEMS";
            return nullptr;
        }
        s.rejection=nullptr;
        s.bluetooth=btSession; s.generation=io.extensionGeneration();
        s.stage=Stage::Arming; s.text="CONNECTED - CHECKING ARM";
        s.instrumentOwned=true;
        if (!instrument.start(Manual::Action::ARM) || (stopped.high && !issue(io,Io::Arm,false,now)))
            return "ARM UNCONFIRMED";
        return nullptr;
    }

    if (s.stage == Stage::Arming) {
        if (!neutral(in)) return "NON-NEUTRAL DURING ARM";
        if (instrument.armed() && s.pending==Io::None && stopped.valid && !stopped.high) {
            s.stage=Stage::Active; s.text="CONTROL ACTIVE";
            discard(); // Only a later request may run a motor.
        }
        return nullptr;
    }
    if (!stopped.valid || stopped.high || !fan.valid || !pump.valid) return "IoT STATE LOST";
    for (unsigned spindle=1; spindle<=3; ++spindle)
        if (instrument.motorState(spindle)==Manual::UNKNOWN) return "MOTOR EVIDENCE LOST";
    if (instrument.result().complete && instrument.result().error!=Manual::Error::NONE) return "INSTRUMENT FAULT";
    if (s.pending!=Io::None && ((s.pending==Io::Pump && s.high && !in.pump) ||
                               (s.pending==Io::Fan && s.high && !in.fan)))
        return "OUTPUT CANCELLED"; // An outstanding ON must never follow an OFF.
    if ((fan.high || pump.high || s.pending!=Io::None) && (motors || in.state || direction))
        return "IoT OUTPUT BUSY";
    const bool pendingPreset=instrument.busy() && instrument.currentAction()==Manual::Action::REGULATE && !instrument.regulationMask();
    if (pendingPreset) return nullptr; // A fresh frame can change owners only after checked mask-zero delivery.
    if ((in.fan || in.pump) && (instrument.motorRunning() || instrument.busy()))
        return "INSTRUMENT BUSY";

    const auto pid=in.regulation();
    const int regulated=pid.mask();
    const bool preset=neutral(in) && !instrument.busy() && !instrument.motorRunning() &&
                      !s.lastState && !fan.high && !pump.high && s.pending==Io::None && !instrument.regulationMatches(pid);
    if (regulated || instrument.regulating() || preset) {
        // A mode transition out of regulated motion must first confirm a zero motor mask.
        if (!regulated && (motors || in.state || direction || in.fan || in.pump)) return "SEND NEUTRAL TO STOP PID";
        if (instrument.busy()) {
            if (instrument.currentAction()!=Manual::Action::REGULATE) return "INSTRUMENT BUSY";
            if (instrument.regulationMask() & ~regulated) return "PID START CANCELLED";
            if (!instrument.regulationMatches(pid)) return "PID CHANGED BEFORE CONFIRMATION";
            return nullptr;
        }
        if (!instrument.selectSpindle(in.spindle+1)) return "SPINDLE CHANGE REJECTED";
        if (instrument.regulationMatches(pid)) return nullptr;
        // A repeated change of gains cannot keep extending the deadline for real feedback.
        if (regulated && instrument.regulationSamplePending()) return "PID CHANGED BEFORE FEEDBACK";
        if (!instrument.regulate(pid)) return "REGULATION REJECTED - STOPPED";
        return nullptr;
    }
    if (s.pending==Io::None && bool(in.fan)!=fan.high) {
        if (!issue(io,Io::Fan,in.fan,now)) return "FAN REQUEST FAILED";
    } else if (s.pending==Io::None && bool(in.pump)!=s.pumpHigh) {
        if ((in.pump || pump.high) && !issue(io,Io::Pump,in.pump,now)) return "PUMP REQUEST FAILED";
        s.pumpHigh=in.pump; // Keep HIGH consumed after the IoT's five-second auto stop.
    }
    if (direction && !instrument.busy() && !instrument.motorRunning()) {
        // USB evidence is a lower bound. Do not repeatedly advance the RELEASE fence
        // when the first frame after neutral still shares its millisecond.
        const auto stamp=uint32_t(evidence/1000);
        if (instrument.newerJoystickEvidence(stamp))
            instrument.onJoystick(100*(in.right-in.left),100*(in.up-in.down),stamp);
    } else instrument.onRelease();

    if (instrument.busy()) {
        const auto action = instrument.currentAction();
        if (action >= Manual::Action::MOTOR1ON && action <= Manual::Action::MOTOR3OFF) {
            const unsigned index = unsigned(action) - unsigned(Manual::Action::MOTOR1ON);
            if ((index % 2 == 0) && !in.motor[index/2]) return "MOTOR START CANCELLED";
        }
        if (s.lastState && (in.state!=s.lastState || unsigned(in.spindle+1)!=instrument.selectedSpindle())) return "PROCEDURE CONFLICT";
        return nullptr;
    }
    if (s.lastState && in.state == s.lastState) return nullptr; // Completed procedures require a new edge.
    if (!instrument.armed()) return "PROCEDURE COMPLETE - DISARMED";
    if (!instrument.selectSpindle(in.spindle+1)) return "SPINDLE CHANGE REJECTED";
    if (in.state) {
        const auto action = in.state==1 ? Manual::Action::CAL_AIR : in.state==2 ? Manual::Action::CAL_LIQUID :
                                          Manual::measureAction(in.spindle+1);
        if (!instrument.start(action)) return "PROCEDURE REJECTED";
    } else {
        // Turn channels OFF first. Each transition must be confirmed before another is sent.
        for (bool on : {false,true}) {
            for (unsigned n=0; n<3; ++n) {
                const auto actual=instrument.motorState(n+1);
                if (actual!=Manual::MOTOR_ON && actual!=Manual::MOTOR_OFF) return "MOTOR STATE UNKNOWN";
                if (bool(in.motor[n])==on && (actual==Manual::MOTOR_ON)!=on)
                    return instrument.start(Manual::motorAction(n+1,on)) ? nullptr : "MOTOR REQUEST FAILED";
            }
        }
    }
    s.lastState=in.state;
    return nullptr;
}
}
