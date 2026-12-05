#ifndef __TCS3200_COLORS_H__
#define __TCS3200_COLORS_H__

#include <esp_timer.h>
#include <stdio.h>
#include <string.h>
#include <esp_task_wdt.h>
#include "SimpleGPIO.h"

class COLORSENSOR {

public: 
COLORSENSOR();
~COLORSENSOR();
void setup(const uint8_t pin[5], uint8_t freq_scale,gpio_isr_t handler);

void setFilter(char COLOR_FILT);

float FreqtoRGB(float freq_val,float RMAX, float RMIN);
private: 
SimpleGPIO gpio[5];
};

#endif // __TCS3200_COLORS_H__