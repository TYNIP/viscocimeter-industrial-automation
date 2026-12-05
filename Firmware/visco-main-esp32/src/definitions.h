#ifndef __DEFINITIONS_H__
#define __DEFINITIONS_H__
#include "QuadratureEncoder.h"
#include "Communication/InstrumentPort.h"
#include "SimpleGPIO.h"
#include "SimpleADC.h"
#include "SimplePWM.h"
#include "FILTER.h"
#include "esp_log.h"
#include "esp_err.h"
#include "Viscometer.h"
#include <stdio.h>
#include <esp_task.h>
#include <esp_task_wdt.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <cstring>
#include <cmath>
#include <cstdio>

uint8_t ADC_PINS[2] = {36,39};
uint8_t TEMP_PIN1 = 34;
uint8_t TEMP_PIN2 = 35;
// GPIO32 is owned by the single 1-Wire probe in config/TemperatureConfig.h.
uint8_t DAC_PIN = 25;
uint8_t MOSFET_PINS[3] = {26,27,13}; // M1, M2, M3
uint8_t POT_PINS[3] = {14,23,33}; // UD, INC, CS1
uint8_t CS_PIN2 = 4;
uint8_t MUX_PINS[2] = {5,15}; // A & B
uint8_t ENC1_PINS[2] = {16,17};
uint8_t ENC2_PINS[2] = {18,19};
uint8_t ENC3_PINS[2] = {21,22};


float deg_per_edge = 0.57;
const double a[4] = {1,0,0,0};
const double b[4] = {0.25,0.25,0.25,0.25};
constexpr unsigned FILTER_SAMPLES = 4;
InstrumentPort bluetooth;
inline void reportExecution(const visc::Evidence& e, bool ok, bool adcFailure, const char* adcStage, int adcError, const char* motorError) {
    bluetooth.report(e,ok,adcFailure,adcStage,adcError,motorError);
}
inline void reportTerminalFailure(const char* motorError,const char* stage,int code) {
    bluetooth.terminalFailure(motorError,stage,code);
}
Viscometer viscometer;
QuadratureEncoder encoders[3];
SimpleGPIO mosfets[3], pot[3];
FILTER filter[6];
SimpleADC adc;

inline void reportAdcSetup(bool ready) {
    const auto& d=adc.diagnostics();
    ESP_LOGI("Viscometer","ADC1 DMA TYPE1 GPIO%u/CH0 GPIO%u/CH3 12bit 12dB rate_hz=%u frame=%u pool=%u timeout_ms=%u init=%s line_fitting=%s",
             unsigned(ADC_PINS[0]),unsigned(ADC_PINS[1]),SimpleADC::SAMPLE_RATE_HZ,SimpleADC::FRAME_BYTES,
             SimpleADC::POOL_BYTES,unsigned(SimpleADC::ACQUISITION_TIMEOUT_US/1000),ready ? "READY" : "FAILED",
             ready ? "READY" : (d.stage && !strcmp(d.stage,"CAL_INIT") ? "FAILED" : "UNCONFIRMED"));
    if (!ready) ESP_LOGE("Viscometer","ADC setup operation=%s err=%d (%s)",
                         d.stage ? d.stage : "UNKNOWN",int(d.error),esp_err_to_name(d.error));
}
inline void reportAdcFault(unsigned samples) {
    const auto& d=adc.diagnostics();
    const auto age=adc.lastValidAgeMs();
    ESP_LOGE("Viscometer","ADC failure op=%s err=%d (%s) ch=%d requested=%u received=%u valid=%u age_ms=%lld overflows=%u filter=%u mv=%d",
             d.stage ? d.stage : "UNKNOWN",int(d.error),esp_err_to_name(d.error),d.channel,d.requested,d.received,
             d.valid,age==UINT32_MAX ? -1LL : static_cast<long long>(age),unsigned(d.overflows),samples,d.mv);
}
#endif
