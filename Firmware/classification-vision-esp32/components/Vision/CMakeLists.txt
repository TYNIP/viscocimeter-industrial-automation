
idf_component_register(
    SRCS "Vision.c" "Calibration.c" "Fusion.c"
    INCLUDE_DIRS "include"
    REQUIRES ImageProcessing
    PRIV_REQUIRES Camera esp_partition esp_rom esp_timer
)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
