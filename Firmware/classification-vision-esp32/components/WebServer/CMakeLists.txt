idf_component_register(
    SRCS
        "WebServer.c"

    INCLUDE_DIRS
        "include"

    PRIV_REQUIRES
        Camera
        ImageProcessing
        Vision
        VisionCommunication
        Wifi
        esp_http_server
        esp_netif
        esp_timer
        espressif__cjson
        lwip

    EMBED_TXTFILES
        "web/index.html"
        "web/network.html"
        "web/vision.html"
)
