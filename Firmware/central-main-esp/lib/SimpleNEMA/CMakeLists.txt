idf_component_register(
    SRCS "SimpleNema.cpp"
    INCLUDE_DIRS "include"
    REQUIRES
        driver
        esp_driver_gptimer
        esp_timer
        esp_rom
)
