#include "QuadratureEncoder.h"
#if CONFIG_IDF_TARGET_ESP32
#include "soc/soc.h"
#include "soc/gpio_reg.h"
#endif

QuadratureEncoder::~QuadratureEncoder()
{
    gpio_isr_handler_remove(_gpio_num[0]);
}

bool QuadratureEncoder::setup(uint8_t gpio_num[], float degrees_per_edge, int64_t timeout_us)
{
    _gpio_num[0] = (gpio_num_t)gpio_num[0];
    _gpio_num[1] = (gpio_num_t)gpio_num[1];
    _degrees_per_edge = degrees_per_edge;
    _timeout_us = timeout_us;
    gpio_config_t io_conf{};
    io_conf.intr_type = GPIO_INTR_ANYEDGE;
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pin_bit_mask = (1ULL << _gpio_num[0]);
    if (gpio_config(&io_conf) != ESP_OK) return false;
    const auto installed = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if (installed != ESP_OK && installed != ESP_ERR_INVALID_STATE) return false;
    if (gpio_isr_handler_add(_gpio_num[0], handleEdge, this) != ESP_OK) return false;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.pin_bit_mask = (1ULL << _gpio_num[1]);
    return gpio_config(&io_conf) == ESP_OK;
}

float QuadratureEncoder::getAngle()
{
    portENTER_CRITICAL(&lock_);
    const auto count=_counts;
    portEXIT_CRITICAL(&lock_);
    return count * _degrees_per_edge;
}

float QuadratureEncoder::getSpeed()
{
    portENTER_CRITICAL(&lock_);
    const auto edge=_prev_micros, interval=_delta_micros;
    const auto direction=_direction;
    portEXIT_CRITICAL(&lock_);
    if (interval<=0 || esp_timer_get_time()-edge>=_timeout_us) return 0;
    return direction * (1000000.0 * _degrees_per_edge) / interval;
}

int8_t QuadratureEncoder::getDirection()
{
    portENTER_CRITICAL(&lock_);
    const auto direction=_direction;
    portEXIT_CRITICAL(&lock_);
    return direction;
}

void QuadratureEncoder::setAngle(float angle)
{
    const int64_t count=angle / _degrees_per_edge;
    portENTER_CRITICAL(&lock_);
    _counts=count;
    portEXIT_CRITICAL(&lock_);
}

void QuadratureEncoder::beginRotation()
{
    portENTER_CRITICAL(&lock_);
    edges_=breaks_=0;
    firstUs_=0;
    tracking_=true;
    portEXIT_CRITICAL(&lock_);
    anchorEdges_=observedBreaks_=0;
    anchorUs_=measuredAtUs_=0;
    lastReadUs_=esp_timer_get_time();
    observedRpm_=0;
}

void QuadratureEncoder::endRotation()
{
    portENTER_CRITICAL(&lock_);
    tracking_=false;
    portEXIT_CRITICAL(&lock_);
}

QuadratureEncoder::RotationReading QuadratureEncoder::rotation()
{
    portENTER_CRITICAL(&lock_);
    const uint32_t edges=edges_, breaks=breaks_;
    const int64_t first=firstUs_, last=_prev_micros;
    const int direction=_direction;
    portEXIT_CRITICAL(&lock_);
    const auto now=esp_timer_get_time();
    const bool missed=now-lastReadUs_>=_timeout_us;
    const bool broken=breaks!=observedBreaks_ || missed;
    lastReadUs_=now;
    observedBreaks_=breaks;
    const bool moving=edges>=2 && now-last<_timeout_us;
    if (broken || !moving) { observedRpm_=0; measuredAtUs_=0; anchorEdges_=0; }
    if (missed && moving) { anchorUs_=last; anchorEdges_=edges; }
    if (moving) {
        if (!anchorEdges_) { anchorUs_=first; anchorEdges_=1; }
        const int64_t elapsed=last-anchorUs_;
        // Report the first complete edge period immediately, then retain the normal averaging interval.
        if (elapsed>0 && (!measuredAtUs_ || elapsed>=_timeout_us)) {
            observedRpm_=direction * double(edges-anchorEdges_) * _degrees_per_edge * (60000000.0/360.0) / elapsed;
            measuredAtUs_=anchorUs_=last;
            anchorEdges_=edges;
        }
    }
    return {observedRpm_,moving,broken,measuredAtUs_};
}

void IRAM_ATTR QuadratureEncoder::handleEdge(void* arg)
{
    static_cast<QuadratureEncoder*>(arg)->handler();
}

void QuadratureEncoder::handler()
{
    const int64_t now=esp_timer_get_time();
#if CONFIG_IDF_TARGET_ESP32
    // The registered IRAM ISR must also work while the flash cache is unavailable.
    const uint32_t input[]={REG_READ(GPIO_IN_REG),REG_READ(GPIO_IN1_REG)};
    const unsigned a=_gpio_num[0], b=_gpio_num[1];
    const unsigned pins=((input[a/32]>>(a%32))&1u) | (((input[b/32]>>(b%32))&1u)<<1);
#else
    const unsigned pins=gpio_get_level(_gpio_num[0]) | (gpio_get_level(_gpio_num[1])<<1);
#endif
    portENTER_CRITICAL_ISR(&lock_);
    // Only A generates interrupts. A repeated A level proves no new edge, regardless of B.
    if (_prev_micros && ((pins ^ _states) & 1u)==0) {
        portEXIT_CRITICAL_ISR(&lock_);
        return;
    }
    const int previousDirection=_direction;
    _delta_micros=now-_prev_micros;
    _prev_micros=now;
    _states=(_states<<2) | pins;
    _direction=_edge_lut[_states & 0x0F];
    _counts+=_direction;
    if (tracking_) {
        if (edges_ && (!_direction || _direction!=previousDirection || _delta_micros<=0 || _delta_micros>=_timeout_us)) {
            ++breaks_;
            edges_=0;
        }
        if (_direction) {
            if (!edges_) firstUs_=now;
            ++edges_;
        }
    }
    portEXIT_CRITICAL_ISR(&lock_);
}
