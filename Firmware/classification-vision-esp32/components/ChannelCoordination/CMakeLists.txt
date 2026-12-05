get_filename_component(shared "${CMAKE_CURRENT_LIST_DIR}/../../../central-main-esp/components/ChannelCoordination" ABSOLUTE)
idf_component_register(
    SRCS "${shared}/ChannelProtocol.cpp" "${shared}/ChannelSession.cpp"
         "${shared}/ChannelRadio.cpp" "${shared}/ChannelTransaction.cpp"
    INCLUDE_DIRS "${shared}/include"
    PRIV_REQUIRES SimpleESPNow esp_wifi esp_timer freertos nvs_flash
)
include("${shared}/LocalKey.cmake")
