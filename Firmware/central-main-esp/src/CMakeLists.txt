# This file was automatically generated for projects
# without default 'CMakeLists.txt' file.

FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.*)

idf_component_register(
    SRCS ${app_sources}
    INCLUDE_DIRS "."
    REQUIRES SimpleUART driver esp_timer freertos nvs_flash SimpleBluetooth SimpleNEMA SimpleGPIO SimpleLCD_I2C SimpleDFPlayer SimpleBuzzer ChannelCoordination
    PRIV_REQUIRES SimpleColor
)
