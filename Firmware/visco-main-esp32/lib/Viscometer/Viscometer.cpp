#include "Viscometer.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

Viscometer::Viscometer()
{
    
} 

Viscometer::~Viscometer()
{
    
}

void Viscometer::setup(const uint8_t muxPins[2], uint8_t dacPin) {
    dac.setup(dacPin);
    for (uint8_t i = 0; i < 2; ++i) mux[i].setupOutput(muxPins[i], true);
}

int Viscometer::returnVisc(int adc_value){
    int viscosity = int(adc_value*0.42424) + 225;
    return viscosity;
}

bool Viscometer::selectSpindle(uint8_t motor)
{
    if (motor < 1 || motor > 4) return false;
    const unsigned selection = motor - 1;
    bool a = mux[0].set(selection & 1);
    bool b = mux[1].set(selection >> 1);
    // TI CD4052B address-to-output delay is up to 720 ns at 5 V, 10 kOhm/50 pF.
    // Allow 2 us after the final selector write; DMA starts later, after fresh rotation.
    if (a && b && motor != 4) esp_rom_delay_us(2);
    const unsigned address = muxAddress();
    ESP_LOGI("Viscometer","MUX_SELECT target=%s address=%u GPIO5=%u GPIO15=%u",
             motor==4 ? "PARK" : "SPINDLE", selection, address & 1u, address >> 1);
    return a && b && address == selection;
}

unsigned Viscometer::muxAddress()
{
    const unsigned a = mux[0].get();
    const unsigned b = mux[1].get();
    return a | (b << 1);
}

bool Viscometer::updateCalibration(int k, int /*m*/)
{
    return dac.setDAC(k);
}
