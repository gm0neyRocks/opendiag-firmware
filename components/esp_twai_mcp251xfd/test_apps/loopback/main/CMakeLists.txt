idf_component_register(
    SRCS "loopback_main.c"
    PRIV_REQUIRES esp_twai_mcp251xfd esp_driver_twai esp_driver_spi esp_timer
)
