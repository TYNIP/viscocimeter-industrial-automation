idf_component_register(
    SRCS "SimpleBuzzer.cpp"
    INCLUDE_DIRS "include"
    REQUIRES SimpleGPIO
    PRIV_REQUIRES esp_driver_ledc esp_timer
)
