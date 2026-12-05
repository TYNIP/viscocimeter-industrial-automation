 #include "SimpleDAC.h"
#include "esp_log.h"

SimpleDAC::SimpleDAC()
{
    
} 

SimpleDAC::~SimpleDAC()
{
    
}
void SimpleDAC::setup(uint8_t DAC_PIN){
    if(DAC_PIN == 25){
        // 1. Configurar el canal del DAC (DAC_CHANNEL_1 es el GPIO25)
        dac_oneshot_config_t dac_cfg = {
            .chan_id = DAC_CHAN_0, // En v5, DAC_CHAN_0 corresponde al Canal 1 (GPIO25)
        };
        // 2. Inicializar el periférico
        ESP_ERROR_CHECK(dac_oneshot_new_channel(&dac_cfg, &dac_handle));
    }
    else if(DAC_PIN == 26){
        // 1. Configurar el canal del DAC (DAC_CHANNEL_1 es el GPIO26)
        dac_oneshot_config_t dac_cfg = {
            .chan_id = DAC_CHAN_1, // En v5, DAC_CHAN_1 corresponde al Canal 2 (GPIO26)
        };
        // 2. Inicializar el periférico
        ESP_ERROR_CHECK(dac_oneshot_new_channel(&dac_cfg, &dac_handle));
    }; 
}

bool SimpleDAC::setDAC(int DAC_VALUE)
{
    const double code = ceil(0.0772727 * (DAC_VALUE - DAC_VALUE * 0.07857));
    if (DAC_VALUE < 0 || code > 255) {
        ESP_LOGE("SimpleDAC","Calibration reference outside DAC range: k=%d",DAC_VALUE);
        return false;
    }
    dac_8bit = uint8_t(code);
    const esp_err_t err=dac_oneshot_output_voltage(dac_handle,dac_8bit);
    if (err!=ESP_OK) ESP_LOGE("SimpleDAC","output_voltage failed: %s (0x%x)",esp_err_to_name(err),unsigned(err));
    return err==ESP_OK;
}

        