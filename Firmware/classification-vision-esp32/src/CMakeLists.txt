idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        Camera
        Vision
        Wifi
        WebServer
        nvs_flash
    PRIV_REQUIRES
        VisionCommunication CloudLink
)
