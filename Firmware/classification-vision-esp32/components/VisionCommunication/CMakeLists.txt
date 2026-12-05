idf_component_register(
    SRCS "VisionCommunication.cpp"
    INCLUDE_DIRS "include"
    REQUIRES ChannelCoordination
    PRIV_REQUIRES Vision esp_wifi esp_timer freertos
)
