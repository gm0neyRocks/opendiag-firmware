/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

/* LILYGO T-2Can-FD (ESP32-S3-WROOM-1U N16R8). CAN0 and CAN1 (see
 * pinout.h) and none of the other features below. The firmware leaves that
 * code out, and a request for it fails with an explicit error. */

/* A second transceiver on the on-chip TWAI controller. This board's CAN1 has
 * its own controller instead, so it is the next feature, not this one. */
#define OPENDIAG_HAS_CAN1 0
/* CAN1 on an MCP2517FD or MCP2518FD (SPI) with its own transceiver, in place of
 * OPENDIAG_HAS_CAN1. A full port: it transmits unless opened listen-only. */
#define OPENDIAG_HAS_CAN1_MCP251XFD 1
/* K-Line transceiver. Not fitted. */
#define OPENDIAG_HAS_KLINE 0
/* J1850 PWM and VPW transceiver. Not fitted. */
#define OPENDIAG_HAS_J1850 0
/* High side OBD drivers, boost and programming voltage. Not fitted. */
#define OPENDIAG_HAS_OBD_HS 0
/* Low side OBD drivers. Not fitted. */
#define OPENDIAG_HAS_OBD_LS 0
/* ADC inputs for programming voltage sense, battery voltage and board ID. Not
 * fitted (GPIO 9, OpenDIAG's board ID input, is the MCP2518FD's INT0 here). */
#define OPENDIAG_HAS_OBD_SENSE 0
/* WS2812 status LED. The board has no user LEDs. */
#define OPENDIAG_HAS_WS2812_LED 0
