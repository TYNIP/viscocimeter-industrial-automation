#pragma once

#include <cstdint>
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_continuous.h"
#include "esp_adc/adc_oneshot.h"

enum AdcReadMode { ADC_READ_RAW, ADC_READ_MV };

class SimpleADC
{
public:
    enum class Result { WAITING, READY, FAILED };
    static constexpr unsigned SAMPLE_RATE_HZ = 20000;
    static constexpr unsigned FRAME_BYTES = 256;
    static constexpr unsigned POOL_BYTES = 4096;
    static constexpr int64_t ACQUISITION_TIMEOUT_US = 100000;

    struct Diagnostics {
        const char* stage = "IDLE";
        esp_err_t error = ESP_OK;
        int channel = -1;
        unsigned requested = 0, received = 0, valid = 0;
        uint32_t overflows = 0;
        int raw = -1;
        int mv = -1;
    };

    const Diagnostics& diagnostics() const { return diagnostics_; }
    uint32_t lastValidAgeMs() const;
    ~SimpleADC();
    void setup(int pin);
    int read(AdcReadMode mode) const;
    bool setup(const uint8_t pins[2]);
    bool start(unsigned input);
    Result poll(int& millivolts);
    bool cancel();
    bool referenceFresh();
    bool stopFailed() const { return cleanupFailed_; }

private:
    adc_continuous_handle_t handle_ = nullptr;
    adc_oneshot_unit_handle_t oneShotHandle_ = nullptr;
    adc_channel_t oneShotChannel_{};
    adc_cali_handle_t calibration_ = nullptr;
    adc_channel_t channels_[2]{};
    int64_t deadline_ = 0;
    bool check(const char* stage, esp_err_t error);
    Result failure(const char* stage, esp_err_t error);
    Diagnostics diagnostics_;
    int64_t lastValidUs_ = -1;
    const char* waitReason_ = "TIMEOUT";
    uint32_t overflowCount_ = 0, overflowBaseline_ = 0;
    bool discardUntilEmpty_ = false;
    bool referenceLost_ = false;
    bool ready_ = false;
    bool running_ = false;
    bool cleanupFailed_ = false;
};
