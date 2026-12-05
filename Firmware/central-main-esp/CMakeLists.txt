cmake_minimum_required(VERSION 3.16.0)
list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/lib"
    "${CMAKE_CURRENT_LIST_DIR}/../iot-extension-esp32/components/SimpleMessage")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(central-main-esp)
