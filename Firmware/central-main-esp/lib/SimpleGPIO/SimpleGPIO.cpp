#include "SimpleGPIO.h"

SimpleGPIO::SimpleGPIO()
{
}

SimpleGPIO::~SimpleGPIO()
{
    if (_initialized) gpio_reset_pin(_gpio_num);
}

bool SimpleGPIO::setup(uint8_t gpio_num, gpio_mode_t mode, gpio_pull_mode_t pull)
{
    if (_initialized || !GPIO_IS_VALID_GPIO(gpio_num) ||
        ((mode & GPIO_MODE_OUTPUT) && !GPIO_IS_VALID_OUTPUT_GPIO(gpio_num)))
        return false;

    _gpio_num = (gpio_num_t)gpio_num;
    // Preload LOW before enabling an output, including on a warm restart.
    if ((mode & GPIO_MODE_OUTPUT) && gpio_set_level(_gpio_num, 0) != ESP_OK)
        return false;

    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = mode;
    io_conf.pin_bit_mask = (1ULL << gpio_num);
    io_conf.pull_up_en = (pull == GPIO_PULLUP_ONLY || pull == GPIO_PULLUP_PULLDOWN)
        ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = (pull == GPIO_PULLDOWN_ONLY || pull == GPIO_PULLUP_PULLDOWN)
        ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE;

    _initialized = gpio_config(&io_conf) == ESP_OK;
    return _initialized;
}

bool SimpleGPIO::set(uint32_t state)
{
    return _initialized && gpio_set_level(_gpio_num, state) == ESP_OK;
}

int SimpleGPIO::get()
{
    return _initialized ? gpio_get_level(_gpio_num) : -1;
}

void SimpleGPIO::addInterrupt(gpio_int_type_t interrupt_type, gpio_isr_t handler, int64_t debounce_time_us)
{
    _debounce_time_us = debounce_time_us;
    gpio_set_intr_type(_gpio_num, interrupt_type);
    gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    gpio_isr_handler_add(_gpio_num, handler, reinterpret_cast<void*>(static_cast<intptr_t>(_gpio_num)));
    _prev_state = get();
}

void SimpleGPIO::setInterruptFlag()
{
    volatile int64_t current_time = esp_timer_get_time();
    _elapsed_time_us = current_time - _prev_time;
    if (_elapsed_time_us >= _debounce_time_us)
    {
        _prev_time = current_time;
        _interrupt_flag = 1;
        _prev_state = _state;
        _state = get();
    }
}

bool SimpleGPIO::interruptAvailable()
{
    if (_interrupt_flag)
    {
        _interrupt_flag = 0;
        return true;
    }
    return false;
}

int64_t SimpleGPIO::getElapsedTime()
{
    return _elapsed_time_us;
}

int SimpleGPIO::getEdge()
{
    if (_prev_state > _state)
        return 0; // Falling edge
    else if (_prev_state < _state)
        return 1; // Rising edge
    else
        return 2; // No change
}
