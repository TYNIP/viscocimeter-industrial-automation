#include "TCS3200_COLORS.h" 

COLORSENSOR::COLORSENSOR()
{
    
} 

COLORSENSOR::~COLORSENSOR()
{
    
}

void COLORSENSOR::setup(const uint8_t pin[5], uint8_t freq_scale,gpio_isr_t handler)
{
    for(uint8_t i = 0; i < 4; i++)
    gpio[i].setup(pin[i], GPO);
    gpio[4].setup(pin[4], GPI);
    gpio[4].addInterrupt(GPIO_INTR_POSEDGE,handler,0);
    if (freq_scale == 0){
    gpio[0].set(0);
    gpio[1].set(0);
    }

    if (freq_scale == 2){
    gpio[0].set(0);
    gpio[1].set(1);
    }

    if (freq_scale == 20){
    gpio[0].set(1);
    gpio[1].set(0);
    }

}

void COLORSENSOR::setFilter(const char COLOR_FILT)
{
    if (COLOR_FILT == 'R')
    {
    gpio[2].set(0);
    gpio[3].set(0);
    }

    else if (COLOR_FILT == 'G')
    {
    gpio[2].set(1);
    gpio[3].set(1);
    }

    else if (COLOR_FILT == 'B')
    {
    gpio[2].set(0);
    gpio[3].set(1);
    }

    else if (COLOR_FILT == 'C')
    {
    gpio[2].set(1);
    gpio[3].set(0);
    }
}

float COLORSENSOR::FreqtoRGB(float freq_val,float RMAX, float RMIN){

                    int val = (int)(((freq_val - RMIN) / (RMAX - RMIN)) * 255.0f);
                    if (val < 0) val = 0;
                    if (val > 255) val = 255;

                    return val;
}

    
