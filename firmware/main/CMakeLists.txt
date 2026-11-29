idf_component_register(
    SRCS
        "main.c"
        "klms_continual.c"
        "adwin.c"
        "features.c"
        "mpu9250.c"
        "diag.c"
    INCLUDE_DIRS "."
    REQUIRES esp_common
    PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_driver_spi esp_timer driver
)

target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -ffast-math)

# Sensor build without editing main.c:
#   idf.py -B build_sensor -DKLMS_SENSOR=1 build
if(KLMS_SENSOR)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE INPUT_MODE=1)
endif()

if(KLMS_DIAG)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE KLMS_DIAG=1)
endif()
