/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "board_features.h"

/* CAN0 with no PIN_CAN0_SILENT: the case can_bus.c handles by keeping a
 * listen-only node off the TX pad. */
#define PIN_CAN0_TX 7
#define PIN_CAN0_RX 6

#define PIN_BUTTON 0
