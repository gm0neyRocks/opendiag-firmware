/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

/* A test board: CAN0 only, on a transceiver with no silent input, and none of
 * the optional features. test_can_driver_nosilent builds can_bus.c against
 * it, whatever OPENDIAG_BOARD the rest of the host build uses. */
#define OPENDIAG_HAS_CAN1 0
#define OPENDIAG_HAS_KLINE 0
#define OPENDIAG_HAS_J1850 0
#define OPENDIAG_HAS_OBD_HS 0
#define OPENDIAG_HAS_OBD_LS 0
#define OPENDIAG_HAS_OBD_SENSE 0
#define OPENDIAG_HAS_WS2812_LED 0
