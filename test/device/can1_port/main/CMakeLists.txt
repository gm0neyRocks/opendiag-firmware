set(FW ${CMAKE_CURRENT_LIST_DIR}/../../../../main)
include(${FW}/firmware.cmake)
list(TRANSFORM OPENDIAG_FW_DIRS PREPEND "${FW}/")
idf_component_register(
    SRCS can1_port_main.c ${FW}/bus/can/can_bus.c ${FW}/bus/bus_tx.c
    INCLUDE_DIRS ${OPENDIAG_FW_DIRS} ${FW}/../boards/t2canfd
    PRIV_REQUIRES esp_twai_mcp251xfd esp_driver_twai esp_driver_spi
                  esp_driver_gpio esp_timer
)
# fd_test() puts the controller in loopback, which the firmware never does.
target_link_options(${COMPONENT_LIB} INTERFACE
                    "-Wl,--wrap=twai_new_node_mcp251xfd")
