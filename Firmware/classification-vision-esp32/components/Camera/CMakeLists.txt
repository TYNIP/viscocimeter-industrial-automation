idf_component_register(
    SRCS "Camera.c"
    INCLUDE_DIRS "include"
    REQUIRES esp32-camera
    PRIV_REQUIRES esp_driver_gpio esp_timer
)
