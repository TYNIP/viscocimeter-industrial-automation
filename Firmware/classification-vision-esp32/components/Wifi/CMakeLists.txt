idf_component_register(
    SRCS "Wifi.c" "WifiProfiles.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES
        VisionCommunication
        esp_wifi
        wpa_supplicant
        esp_netif
        esp_event
        esp_timer
        freertos
        lwip
        nvs_flash
        mbedtls
        esp_hw_support
)

# PlatformIO compiles component sources separately from the IDF crypto target.
idf_component_get_property(mbedtls_dir mbedtls COMPONENT_DIR)
idf_component_get_property(supplicant_dir wpa_supplicant COMPONENT_DIR)
set(psa_dir "${mbedtls_dir}/mbedtls/tf-psa-crypto")
target_include_directories(${COMPONENT_LIB} PRIVATE
    "${supplicant_dir}/esp_supplicant/include"
    "${psa_dir}/include"
    "${psa_dir}/drivers/builtin/include"
)
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    TF_PSA_CRYPTO_USER_CONFIG_FILE="mbedtls/esp_config.h"
)
