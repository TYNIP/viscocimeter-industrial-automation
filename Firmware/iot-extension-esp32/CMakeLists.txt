cmake_minimum_required(VERSION 3.16.0)
list(APPEND EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/../central-main-esp/components/SimpleContinuousServo"
    "${CMAKE_CURRENT_LIST_DIR}/../central-main-esp/components/SimplePWM")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Build src, its declared dependencies, and PlatformIO's generated support component.
set(COMPONENTS src __pio_env)
project(iot-extension-esp32 VERSION 0.1.0)
