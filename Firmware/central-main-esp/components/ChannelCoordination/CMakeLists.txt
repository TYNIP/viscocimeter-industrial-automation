set(extension_src "${CMAKE_CURRENT_LIST_DIR}/../../../iot-extension-esp32/src")
idf_component_register(SRCS "ChannelProtocol.cpp" "ChannelSession.cpp" "ChannelRadio.cpp" "ChannelTransaction.cpp"
    "Extension.cpp" "${extension_src}/IoT/ExtensionLink.cpp"
    INCLUDE_DIRS "include" "${extension_src}/IoT"
    PRIV_REQUIRES SimpleESPNow SimpleMessage esp_wifi esp_timer esp_hw_support esp_driver_uart freertos nvs_flash)
include("LocalKey.cmake")
include("${extension_src}/IoT/LocalKey.cmake")
