idf_component_register(
    SRCS "SimpleContinuousServo.cpp"
    INCLUDE_DIRS "include"
    REQUIRES SimplePWM esp_driver_ledc
)
