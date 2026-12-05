#ifndef __VISCOMETER_H__
#define __VISCOMETER_H__
#include "SimpleADC.h"
#include "SimpleGPIO.h"
#include "SimpleDAC.h"
#include "SimplePWM.h"
#include <esp_task.h>
#include <stdio.h>
#include <esp_timer.h>

class Viscometer
{
private:
    SimpleGPIO mux[2];
    SimpleDAC dac;

    
public:
    Viscometer();
    ~Viscometer();

    void setup(const uint8_t muxPins[2], uint8_t dacPin);
    bool updateCalibration(int k, int m);
    bool selectSpindle(uint8_t motor);
    unsigned muxAddress();
    int returnVisc(int adc_value);

};


#endif // __VISCOMETER_H__
