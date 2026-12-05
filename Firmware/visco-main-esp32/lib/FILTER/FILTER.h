#pragma once

class FILTER {
public:
    void setup(const double (&a)[4], const double (&b)[4])
    {
        for (int i = 0; i < 4; ++i) {
            a_[i] = a[i];
            b_[i] = b[i];
            inputs_[i] = 0.0;
        }
        for (double& output : outputs_) output = 0.0;
    }

    double apply(double input)
    {
        for (int i = 3; i > 0; --i) inputs_[i] = inputs_[i - 1];
        inputs_[0] = input;

        double output = 0.0;
        for (int i = 0; i < 4; ++i) output += b_[i] * inputs_[i];
        for (int i = 1; i < 4; ++i) {
            if (a_[i] != 0.0) output -= a_[i] * outputs_[i - 1];
        }
        output /= a_[0];

        for (int i = 2; i > 0; --i) outputs_[i] = outputs_[i - 1];
        outputs_[0] = output;
        return output;
    }

private:
    double a_[4] = {1.0};
    double b_[4] = {};
    double inputs_[4] = {};
    double outputs_[3] = {};
};
