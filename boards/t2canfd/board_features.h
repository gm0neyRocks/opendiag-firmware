/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

/* LILYGO T-2Can-FD (ESP32-S3-WROOM-1U N16R8). This port uses CAN0 only (see
 * pinout.h) and has none of the features below. The firmware leaves that code
 * out, and a request for it fails with an explicit error. */

/* CAN1 transceiver on the AUX_CAN header. The board's second bus is an
 * MCP2518FD on SPI, which this firmware has no driver for, not a second
 * transceiver on the on-chip TWAI controller, so it is not this feature. */
#define OPENDIAG_HAS_CAN1 0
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
