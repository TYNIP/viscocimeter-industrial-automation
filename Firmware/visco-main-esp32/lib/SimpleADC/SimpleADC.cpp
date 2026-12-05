#include "SimpleADC.h"

#include "esp_adc/adc_cali_scheme.h"
#include "esp_err.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace {
adc_oneshot_unit_handle_t adc1 = nullptr;
unsigned adc1Users = 0;
bool IRAM_ATTR onOverflow(adc_continuous_handle_t, const adc_continuous_evt_data_t*, void* context)
{
    // Single ISR writer. The foreground only reads this aligned counter.
    auto* count = static_cast<uint32_t*>(context);
    __atomic_store_n(count, __atomic_load_n(count, __ATOMIC_RELAXED) + 1, __ATOMIC_RELAXED);
    return false;
}
}

bool SimpleADC::check(const char* stage, esp_err_t error)
{
    if (error == ESP_OK) return true;
    diagnostics_.stage = stage;
    diagnostics_.error = error;
    ESP_LOGE("SimpleADC","%s: %s (%d), channel=%d",stage,esp_err_to_name(error),int(error),diagnostics_.channel);
    return false;
}

SimpleADC::Result SimpleADC::failure(const char* stage, esp_err_t error)
{
    if (running_) diagnostics_.overflows = __atomic_load_n(&overflowCount_, __ATOMIC_RELAXED) - overflowBaseline_;
    check(stage, error);
    return Result::FAILED;
}

uint32_t SimpleADC::lastValidAgeMs() const
{
    if (lastValidUs_ < 0) return UINT32_MAX;
    return uint32_t((esp_timer_get_time() - lastValidUs_) / 1000);
}

SimpleADC::~SimpleADC()
{
    if (!cancel()) return;
    if (calibration_) adc_cali_delete_scheme_line_fitting(calibration_);
    if (oneShotHandle_ && --adc1Users == 0) {
        adc_oneshot_del_unit(adc1);
        adc1 = nullptr;
    }
}

void SimpleADC::setup(int pin)
{
    adc_unit_t unit;
    ESP_ERROR_CHECK(handle_ || oneShotHandle_ ? ESP_ERR_INVALID_STATE : ESP_OK);
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(pin, &unit, &oneShotChannel_));
    ESP_ERROR_CHECK(unit == ADC_UNIT_1 ? ESP_OK : ESP_ERR_INVALID_ARG);

    if (!adc1) {
        adc_oneshot_unit_init_cfg_t config{};
        config.unit_id = unit;
        config.clk_src = ADC_RTC_CLK_SRC_DEFAULT;
        config.ulp_mode = ADC_ULP_MODE_DISABLE;
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&config, &adc1));
    }
    oneShotHandle_ = adc1;
    ++adc1Users;

    adc_oneshot_chan_cfg_t channel{};
    channel.atten = ADC_ATTEN_DB_12;
    channel.bitwidth = ADC_BITWIDTH_12;
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1, oneShotChannel_, &channel));

    adc_cali_line_fitting_config_t calibration{};
    calibration.unit_id = unit;
    calibration.atten = channel.atten;
    calibration.bitwidth = channel.bitwidth;
    calibration.default_vref = 1100;
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&calibration, &calibration_));
}

int SimpleADC::read(AdcReadMode mode) const
{
    ESP_ERROR_CHECK(oneShotHandle_ && calibration_ ? ESP_OK : ESP_ERR_INVALID_STATE);
    int reading = -1;
    if (mode == ADC_READ_MV) {
        ESP_ERROR_CHECK(adc_oneshot_get_calibrated_result(oneShotHandle_, calibration_, oneShotChannel_, &reading));
    } else {
        ESP_ERROR_CHECK(adc_oneshot_read(oneShotHandle_, oneShotChannel_, &reading));
    }
    ESP_ERROR_CHECK(reading >= 0 ? ESP_OK : ESP_ERR_INVALID_RESPONSE);
    return reading;
}

bool SimpleADC::setup(const uint8_t pins[2])
{
    if (oneShotHandle_ || running_ || cleanupFailed_) return check("HANDLE",ESP_ERR_INVALID_STATE);
    diagnostics_ = {};
    lastValidUs_ = -1;
    adc_digi_pattern_config_t pattern[2]{};
    for (unsigned i=0;i<2;++i) {
        adc_unit_t unit;
        adc_channel_t channel;
        auto err=adc_continuous_io_to_channel(pins[i], &unit, &channel);
        if (!check("MAP",err) || !check("UNIT",unit==ADC_UNIT_1 ? ESP_OK : ESP_ERR_INVALID_ARG)) return false;
        if (handle_ && channels_[i]!=channel) return check("MAP",ESP_ERR_INVALID_ARG);
        channels_[i] = channel;
        pattern[i].unit = ADC_UNIT_1;
        pattern[i].channel = channels_[i];
        pattern[i].atten = ADC_ATTEN_DB_12;
        pattern[i].bit_width = ADC_BITWIDTH_12;
    }

    if (handle_) return ready_; // Already prepared for these two channels; motor is still off.
    adc_continuous_handle_cfg_t buffers{};
    buffers.conv_frame_size = FRAME_BYTES;
    buffers.max_store_buf_size = POOL_BYTES;
    buffers.flags.flush_pool = 1;
    const bool allocated=check("HANDLE",adc_continuous_new_handle(&buffers, &handle_));

    adc_continuous_config_t config{};
    config.adc_pattern = pattern;
    config.pattern_num = 2;
    config.sample_freq_hz = SAMPLE_RATE_HZ;
    config.conv_mode = ADC_CONV_SINGLE_UNIT_1;

    adc_cali_line_fitting_config_t calibration{};
    calibration.unit_id = ADC_UNIT_1;
    calibration.atten = ADC_ATTEN_DB_12;
    calibration.bitwidth = ADC_BITWIDTH_12;
    calibration.default_vref = 1100;
    adc_continuous_evt_cbs_t callbacks{};
    callbacks.on_pool_ovf = onOverflow;
    ready_ = allocated && check("CONFIG",adc_continuous_config(handle_, &config)) &&
             check("CALLBACK",adc_continuous_register_event_callbacks(handle_, &callbacks, &overflowCount_)) &&
             (calibration_ || check("CAL_INIT",adc_cali_create_scheme_line_fitting(&calibration, &calibration_)));
    if (ready_) diagnostics_.stage = "CONFIGURED";
    // IDF 6.1 can return an INIT handle even when DMA interrupt allocation fails.
    if (!ready_) cancel();
    return ready_;
}

bool SimpleADC::start(unsigned input)
{
    if (!ready_ || running_ || cleanupFailed_ || input >= 2) return check("START",ESP_ERR_INVALID_STATE);
    diagnostics_ = {};
    diagnostics_.channel = int(channels_[input]);
    lastValidUs_ = -1;
    waitReason_ = "TIMEOUT";
    discardUntilEmpty_ = referenceLost_ = false;
    overflowBaseline_ = __atomic_load_n(&overflowCount_, __ATOMIC_RELAXED);
    auto err = adc_continuous_flush_pool(handle_);
    if (check("FLUSH",err)) {
        err = adc_continuous_start(handle_);
        if (check("START",err)) {
            deadline_ = esp_timer_get_time() + ACQUISITION_TIMEOUT_US;
            running_ = true;
            return true;
        }
    }
    // A configured handle reporting INVALID_STATE may already be running.
    running_ = err == ESP_ERR_INVALID_STATE;
    return false;
}

SimpleADC::Result SimpleADC::poll(int& millivolts)
{
    if (!running_ || !ready_) return failure("READ",ESP_ERR_INVALID_STATE);
    if (diagnostics_.mv >= 0) {
        diagnostics_.requested = diagnostics_.received = diagnostics_.valid = 0;
        diagnostics_.raw = diagnostics_.mv = -1;
    }

    adc_digi_output_data_t frame[FRAME_BYTES / SOC_ADC_DIGI_RESULT_BYTES];
    static_assert(sizeof(frame) == FRAME_BYTES);
    int newest = -1;
    bool drained = false;
    const auto previousOverflows = diagnostics_.overflows;
    // Drain at most one pool plus one empty check. Service STOP between polls.
    for (unsigned i = 0; i <= POOL_BYTES / FRAME_BYTES && esp_timer_get_time() < deadline_; ++i) {
        uint32_t size = 0;
        diagnostics_.requested += sizeof(frame);
        const auto err = adc_continuous_read(handle_, reinterpret_cast<uint8_t*>(frame), sizeof(frame), &size, 0);
        if (err == ESP_ERR_TIMEOUT) { drained = true; break; }
        if (err != ESP_OK) return failure("READ",err);
        diagnostics_.received += size;
        if (size == 0 || size > sizeof(frame) || size % SOC_ADC_DIGI_DATA_BYTES_PER_CONV)
            return failure("FRAME",ESP_ERR_INVALID_SIZE);
        for (unsigned n = 0; n < size / sizeof(frame[0]); ++n) {
            const auto& value = frame[n].type1;
            if (value.channel == diagnostics_.channel) {
                newest = value.data;
                ++diagnostics_.valid;
            }
        }
    }

    diagnostics_.overflows = __atomic_load_n(&overflowCount_, __ATOMIC_RELAXED) - overflowBaseline_;
    if (diagnostics_.overflows != previousOverflows) waitReason_ = "OVERFLOW";
    else if (!drained && esp_timer_get_time() < deadline_) waitReason_ = "BACKLOG";
    else if (diagnostics_.received && !diagnostics_.valid) waitReason_ = "CHANNEL";

    const bool discard = discardUntilEmpty_ || !drained || diagnostics_.overflows != previousOverflows;
    if (discard) referenceLost_ = true;
    discardUntilEmpty_ = !drained;
    if (!discard && newest >= 0 && esp_timer_get_time() < deadline_) {
        int mv = -1;
        const auto err = adc_cali_raw_to_voltage(calibration_, newest, &mv);
        if (err != ESP_OK) return failure("CONVERT",err);
        if (mv < 0) return failure("VOLTAGE",ESP_ERR_INVALID_RESPONSE);
        const auto ovf = __atomic_load_n(&overflowCount_, __ATOMIC_RELAXED) - overflowBaseline_;
        const auto now = esp_timer_get_time();
        if (ovf != diagnostics_.overflows) {
            diagnostics_.overflows = ovf;
            waitReason_ = "OVERFLOW";
            discardUntilEmpty_ = referenceLost_ = true;
        } else if (now < deadline_) {
            diagnostics_.raw = newest;
            diagnostics_.mv = millivolts = mv;
            diagnostics_.stage = "VALID";
            diagnostics_.error = ESP_OK;
            referenceLost_ = false;
            lastValidUs_ = now;
            deadline_ = now + ACQUISITION_TIMEOUT_US;
            waitReason_ = "TIMEOUT";
            return Result::READY;
        }
    }
    if (esp_timer_get_time() >= deadline_) return failure(waitReason_,ESP_ERR_TIMEOUT);
    return Result::WAITING;
}

bool SimpleADC::referenceFresh()
{
    if (!running_ || !ready_ || lastValidUs_ < 0) return check("NO_SAMPLE",ESP_ERR_INVALID_STATE);
    const auto overflows = __atomic_load_n(&overflowCount_, __ATOMIC_RELAXED) - overflowBaseline_;
    if (overflows != diagnostics_.overflows) {
        diagnostics_.overflows = overflows;
        waitReason_ = "OVERFLOW";
        referenceLost_ = discardUntilEmpty_ = true;
    }
    if (esp_timer_get_time() >= deadline_) return check(waitReason_,ESP_ERR_TIMEOUT);
    if (referenceLost_) return check(waitReason_,ESP_ERR_INVALID_RESPONSE);
    return true;
}

bool SimpleADC::cancel()
{
    if (cleanupFailed_) return false;
    if (running_ && !check("STOP",adc_continuous_stop(handle_))) {
        cleanupFailed_ = true;
        return false;
    }
    running_ = ready_ = false;
    // Releasing I2S0 makes the next setup reset the peripheral, descriptors and ring.
    if (handle_ && !check("DEINIT",adc_continuous_deinit(handle_))) {
        cleanupFailed_ = true;
        return false;
    }
    handle_ = nullptr;
    return true;
}
