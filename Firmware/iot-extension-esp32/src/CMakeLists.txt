idf_component_register(
    SRCS "main.cpp" "Expansion/Expansion.cpp" "Expansion/ClassificationServo.cpp" "IoT/IoT.cpp" "IoT/ExtensionLink.cpp"
    INCLUDE_DIRS "."
    PRIV_INCLUDE_DIRS "../../central-main-esp/components/ChannelCoordination/include"
    PRIV_REQUIRES SimpleContinuousServo SimpleGPIO SimpleMessage SimpleESPNow esp_wifi esp_timer esp_hw_support freertos log
)
include("IoT/LocalKey.cmake")
