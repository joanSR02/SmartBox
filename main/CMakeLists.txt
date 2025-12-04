idf_component_register(SRCS "main.c" "libs/protocolo/protocolo.c"
                       PRIV_REQUIRES spi_flash nvs_flash sdmmc fatfs bt esp32-camera
                       INCLUDE_DIRS "." "libs/protocolo")