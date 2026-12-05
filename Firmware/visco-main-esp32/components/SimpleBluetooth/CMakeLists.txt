idf_component_register(
    SRCS "SimpleBluetooth.cpp"
    INCLUDE_DIRS "include"
    REQUIRES
        bt
        nvs_flash
        esp_hw_support
        esp_timer
)
