#pragma once

class PID
{
public:
    PID();
    ~PID();
    void setup(const float gains[3], float dt);
    float calculate(float error);
    float calculate(float error, float dt, float lower, float upper);

private:
    float _kp = 0, _ki = 0, _kd = 0;
    float _dt = 0, _prev_error = 0;
    double _integral = 0;
};
