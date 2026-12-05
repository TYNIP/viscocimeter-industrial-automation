#include "IoT/IoT.h"
#include "Expansion/Expansion.h"
#include "config/settings.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" void app_main()
{
    Expansion::setup();
    IoT::setup();

    while (true)
    {
        Expansion::update();
        IoT::update();
        vTaskDelay(pdMS_TO_TICKS(UPDATE_INTERVAL_MS));
    }
}
