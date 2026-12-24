/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "bus.h"
#include "can_frame.h"

void can_print_stat(void);
/** The interrupt queue's depth, high-water mark and drops. Read-only. */
void can_print_rx_stat(void);
esp_err_t can_bus_setup(int baud_rate);
/** Failure retains resources; retry teardown before setup. */
esp_err_t can_bus_teardown(void);
/**
 * Route the TWAI controller's next open to the OBD socket (pins 6/14, false)
 * or to a second transceiver on it (the AUX_CAN header J3, true), which always
 * opens listen-only. Refused with ESP_ERR_INVALID_STATE while the bus is open,
 * and ESP_ERR_NOT_SUPPORTED on a board without one. Not kept across a reset.
 * A CAN1 with its own controller is a bus of its own instead: can1_bus_ops.
 * Callers above vif use vif_can_use_aux(), which covers both.
 */
esp_err_t can_bus_use_aux(bool aux);
bool can_bus_aux(void);
/** Hold CAN0's transmit pad recessive where the board has no silent input, and
 * take a CAN controller outside this chip off its bus, whatever state a crash
 * left it in. Call once at start, before any bus is opened. */
void can_bus_quiet(void);
int can_send(const struct can_frame *frame);
int can_receive(struct can_frame *frame, TickType_t ticks_to_wait);

/**
 * @brief CAN behind the same vtable as every other bus.
 *
 * Frames cross it as bytes; can_frame.h has the format and the two calls
 * that apply it.
 */
extern const bus_ops_t can_bus_ops;

/** The second port, on a board with OPENDIAG_HAS_CAN1_MCP251XFD. Independent of
 * can_bus_ops: both can be open at once, and this one carries CAN FD. */
extern const bus_ops_t can1_bus_ops;
