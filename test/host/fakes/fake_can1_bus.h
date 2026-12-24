/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

/**
 * @file fake_can1_bus.h
 * @brief A second CAN port behind can1_bus_ops, FD included.
 *
 * Only what a client of two ports needs to see; fake_can_bus.h stays the
 * stand-in for CAN0 and its ECU.
 */

#include "bus.h"

typedef struct {
    bool open;
    int opens;
    bus_cfg_t cfg;
    int sends;           /* calls, whether or not they succeeded */
    uint32_t last_flags; /* of the most recent send */
    bus_msg_t last;      /* its data is in last_data */
    uint8_t last_data[64];
    bool full;      /* refuse every send */
    bool fail_open; /* no controller */
} fake_can1_t;

extern fake_can1_t fake_can1;

void fake_can1_reset(void);

/** One frame waiting to be received. */
void fake_can1_stage(uint32_t id, const uint8_t *data, uint8_t len, uint8_t fd,
                     uint32_t timestamp_us);
