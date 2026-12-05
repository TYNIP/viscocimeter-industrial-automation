#ifndef __SIMPLEDAC_H__
#define __SIMPLEDAC_H__
#include <esp_task.h>
#include <stdio.h>
#include <esp_timer.h>
#include "driver/dac_oneshot.h"
#include <math.h>
class SimpleDAC
{
private:
    dac_oneshot_handle_t dac_handle;
    uint8_t dac_8bit;
    
public:
    SimpleDAC();
    ~SimpleDAC();

    void setup(uint8_t DAC_PIN);
    bool setDAC(int DAC_VALUE);
};

#endif // __SIMPLEDAC_H__