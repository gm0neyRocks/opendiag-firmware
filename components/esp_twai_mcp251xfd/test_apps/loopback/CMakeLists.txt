# Loopback self-test for esp_twai_mcp251xfd on the LILYGO T-2Can-FD.
#
#   idf.py set-target esp32s3 build flash monitor
#
# Runs the MCP2518FD in internal loopback mode: no CAN wiring, no other
# node, nothing driven onto a bus. It proves SPI, CRC, the INT# line, the
# FIFOs and the driver before the chip is ever connected to a vehicle.
cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/../../..)
set(COMPONENTS main)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(mcp251xfd_loopback)
