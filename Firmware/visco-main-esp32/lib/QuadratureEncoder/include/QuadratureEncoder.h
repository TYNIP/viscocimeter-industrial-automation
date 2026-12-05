#pragma once
#include <driver/gpio.h>
#include <esp_timer.h>
#include <esp_attr.h>
#include <freertos/FreeRTOS.h>

class QuadratureEncoder
{
public:
    struct RotationReading { double rpm; bool moving, broken; int64_t measuredAtUs; };
    bool setup(uint8_t gpio_num[], float degrees_per_edge, int64_t timeout_us = 100000);
    ~QuadratureEncoder();
    float getAngle();
    float getSpeed();
    int8_t getDirection();
    void setAngle(float angle);
    void beginRotation();
    void endRotation();
    RotationReading rotation();

private:
    static void IRAM_ATTR handleEdge(void*);
    void IRAM_ATTR handler();
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    gpio_num_t _gpio_num[2]{};
    float _degrees_per_edge=0;
    int64_t _counts=0, _timeout_us=0, _prev_micros=0, _delta_micros=0;
    uint8_t _states=0;
    int8_t _direction=0;
    const int8_t _edge_lut[16] = {0,0,0,-1,0,0,1,0,0,1,0,0,-1,0,0,0};

    bool tracking_=false;
    uint32_t edges_=0, breaks_=0, observedBreaks_=0, anchorEdges_=0;
    int64_t firstUs_=0, anchorUs_=0, lastReadUs_=0, measuredAtUs_=0;
    double observedRpm_=0;
};