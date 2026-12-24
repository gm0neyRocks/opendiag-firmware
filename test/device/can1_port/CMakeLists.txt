# Bench test of can_bus.c on the LILYGO T-2Can-FD: CAN0 wired to CAN1
# (CANH-CANH, CANL-CANL, terminated), with nothing else on the bus.
#
#   idf.py set-target esp32s3 build flash monitor
cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/../../../components)
set(COMPONENTS main)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(can1_port_bench)
