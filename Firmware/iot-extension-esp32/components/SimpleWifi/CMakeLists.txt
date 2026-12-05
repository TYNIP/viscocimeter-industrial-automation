idf_component_register(
    SRCS "SimpleWifi.cpp"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES esp_wifi esp_event esp_netif nvs_flash esp_timer log
)
