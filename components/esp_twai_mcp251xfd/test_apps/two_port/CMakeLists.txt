# Two-port bus test for esp_twai_mcp251xfd on the LILYGO T-2Can-FD: wire CAN0
# to CAN1 (CANH-CANH, CANL-CANL, terminated), with nothing else on the bus.
#
#   idf.py set-target esp32s3 build flash monitor

cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/../../..)
set(COMPONENTS main)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(mcp251xfd_two_port)
