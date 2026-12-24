/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

/**
 * @file gvret.h
 * @brief The GVRET binary protocol, as SavvyCAN speaks it.
 *
 * The one front-end that uses both CAN ports at once: every frame names its
 * bus, 0 for CAN0 and 1 for CAN1. Both open at 500 kbit/s when the front-end
 * starts, and the client changes that with SETUP_CANBUS.
 */

#include <stdbool.h>
#include <stdint.h>

/** Sent by a client to ask for the binary protocol; it opens with two. */
#define GVRET_BINARY_MODE 0xE7

/**
 * @brief CAN1's CAN FD data bit rate, or 0 for classic CAN. Default 2 Mbit/s.
 *
 * What a bus opens with until the client sets its own, which SavvyCAN has done
 * since October 2026. Takes effect when the bus is next opened.
 * @return false for a rate the controller is not set up for.
 */
bool gvret_set_data_rate(uint32_t rate);
uint32_t gvret_data_rate(void);

void gvret_register(void);
