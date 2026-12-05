idf_component_register(
    SRCS "SimpleColor.cpp"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio esp_driver_pcnt esp_timer freertos
)
