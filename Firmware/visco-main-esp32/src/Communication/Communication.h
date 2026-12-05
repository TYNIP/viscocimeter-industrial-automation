#pragma once

namespace Communication {

enum class Command {
    NONE,
    OFF,
    MOTOR1ON, MOTOR1OFF,
    MOTOR2ON, MOTOR2OFF,
    MOTOR3ON, MOTOR3OFF,
    CALIBRATE,
    MEASURE1, MEASURE2, MEASURE3,
    WASHING
};

enum class State { OFF, MANUAL, CALIBRATION, MEASURING, WASHING, FAULT };
enum class Completion { FAILED, HARDWARE, SOFTWARE_ONLY };
enum class MotorState { UNKNOWN, OFF, ON };

struct Status {
    State state = State::FAULT;
    MotorState motors[3] = {};
    unsigned measurementMotor = 0;
    int viscosity = -1;
    double rpm = 0;
    bool rpmAvailable = true;
    bool softwareMotors[2] = {};
};

void setup();
// When true, stop the drive before taking a command from the new session.
bool update(State state);
Command command(State state);
// Publish actual hardware state before sending the completion response.
void done(const Status& status, Completion completion);
bool telemetryDue();
void telemetry(const Status& status);
bool shutdownRequired();
// Call after attempting the hardware shutdown.
void disconnect();

} // namespace Communication
