/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief CAN bit rates the TWAI controller is set up for.
 *
 * The controller takes its rate at install time, so a rate outside this list
 * must be refused before any bus is torn down. can_bus.c and the J2534 core
 * both use this table, so the two cannot disagree.
 */
static inline bool can_rate_supported(uint32_t bitrate) {
    switch (bitrate) {
    case 1000000:
    case 500000:
    case 250000:
    case 125000:
    case 50000:
        return true;
    default:
        return false;
    }
}

/**
 * @brief CAN FD data phase bit rates offered.
 *
 * Each divides the 40 MHz controller clock exactly. 8 Mbit/s would too, but
 * the T-2Can-FD's transceiver does not carry it (measured: clean to 5).
 */
static inline bool can_data_rate_supported(uint32_t bitrate) {
    switch (bitrate) {
    case 1000000:
    case 2000000:
    case 4000000:
    case 5000000:
        return true;
    default:
        return false;
    }
}
