
idf_component_register(
    SRCS
        "ImageProcessing.c"
        "Illumination.c"
        "Morphology.c"
        "Structure.c"
        "roi_config.c"

    INCLUDE_DIRS
        "include"
        "config"

    REQUIRES
        esp32-camera

    PRIV_REQUIRES
        espressif__esp_jpeg
        nvs_flash
)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
