/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "board_features.h"

/* LILYGO T-2Can-FD V1.0 (ESP32-S3-WROOM-1U N16R8). Pin assignments from
 * LILYGO's T-2Can-FD V1.0 schematic and libraries/private_library/pin_config.h
 * in Xinyuan-LilyGO/T-2Can.
 *
 * Only the signals this board has and the firmware can use are defined. The
 * board has no CAN1 transceiver, K-Line, J1850, OBD high side or low side
 * drivers, boost, WS2812 LED, or OBD voltage and board ID sense. Those macros
 * stay undefined, so any code that needs them fails to compile on this board
 * until the feature gating removes it.
 *
 * Not used by this firmware, and left alone: the MCP2518FD's INT0 (9) and
 * INT1 (3). GPIO 35 to 37 belong to the module's octal PSRAM. */

/* CAN0 transceiver (Mornsun TD501MCAN, isolated module). It has TXD, RXD and
 * the bus pins only: no silent or standby input, so PIN_CAN0_SILENT is not
 * defined. Without it the CAN driver keeps listen-only from driving the bus by
 * not routing the TWAI TX signal to the pad at all and holding the pad
 * recessive (see can_bus.c). */
#define PIN_CAN0_TX 7
#define PIN_CAN0_RX 6

/* CAN1: MCP2518FD CAN FD controller on SPI, with a 40 MHz crystal and its own
 * TD501MCAN. Used for classic CAN. It stays in configuration mode, off its
 * bus, until it is opened. */
#define PIN_CAN1_SCK 12
#define PIN_CAN1_MOSI 11
#define PIN_CAN1_MISO 13
#define PIN_CAN1_CS 10
#define PIN_CAN1_INT 8 /* INT#, active low */

/* BOOT button (SW1), the boot strap pin, used as the user button as on
 * OpenDIAG hardware v1. */
#define PIN_BUTTON 0
