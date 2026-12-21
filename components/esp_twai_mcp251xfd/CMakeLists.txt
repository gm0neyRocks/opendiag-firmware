idf_component_register(
    SRCS "src/esp_twai_mcp251xfd.c" "src/mcp251xfd_core.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES esp_driver_twai esp_driver_spi esp_driver_gpio
    PRIV_REQUIRES esp_timer
)
