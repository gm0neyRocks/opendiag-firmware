/*
 * SPDX-FileCopyrightText: 2026 gm0ney
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdint.h>

#include "esp_twai.h"
#include "driver/spi_master.h"
#include "hal/gpio_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Most frames the chip's transmit FIFO holds (8 with FD enabled). The driver
 * can hold this many besides tx_queue_depth before on_tx_done. */
#define TWAI_MCP251XFD_TX_FIFO_DEPTH 16

/**
 * @brief MCP2517FD / MCP2518FD node configuration
 *
 * The node follows the esp_driver_twai node API (twai_node_enable(),
 * twai_node_transmit(), callbacks and so on), with these differences from the
 * on-chip controller:
 *
 *  - Callbacks run in the driver's worker task, not in an ISR. Callbacks
 *    written for ISR context (FromISR calls) work unchanged.
 *  - twai_node_receive_from_isr() works only inside on_rx_done, as on chip.
 *  - With fail_retry_cnt 0 (one shot) or > 0 (three attempts), a frame that
 *    runs out of attempts fails every frame queued behind it as well.
 *  - Disabling the node reports every frame not yet sent through on_tx_done
 *    with is_tx_success false.
 *  - Mask filters only (no range filters, no dual filters, no ID lists).
 */
typedef struct {
    struct {
        gpio_num_t cs_gpio;  /**< SPI chip select */
        gpio_num_t int_gpio; /**< INT# (the main interrupt, active low) */
    } io_cfg;
    uint32_t spi_clock_hz; /**< 0 for the default: 16 MHz with a 40 MHz crystal
                                (erratum: at most 0.85 * SYSCLK / 2) */
    uint32_t
        oscillator_hz; /**< Crystal: 40000000 (default when 0) or 20000000 */
    twai_timing_basic_config_t bit_timing;  /**< Nominal (arbitration) rate */
    twai_timing_basic_config_t data_timing; /**< FD data rate; bitrate 0 keeps
                                                 the node classic CAN only */
    int fail_retry_cnt; /**< -1 retry forever, 0 one shot, > 0 three tries */
    uint32_t tx_queue_depth; /**< Software queue in front of the chip FIFO */
    uint32_t timestamp_resolution_hz; /**< 0 leaves header.timestamp 0;
                                           otherwise the chip's 1 us receive
                                           time stamp in this resolution */
    uint32_t task_priority; /**< Worker task; 0 for configMAX_PRIORITIES - 2 */
    int task_core;          /**< Worker task core; -1 for no affinity */
    struct {
        uint32_t enable_loopback : 1; /**< Internal loopback: no bus at all */
        uint32_t enable_listen_only : 1; /**< Never drives the bus: no ACK, no
                                              error flags, no frames */
    } flags;
} twai_mcp251xfd_node_config_t;

/**
 * @brief Create a TWAI node on an MCP2517FD or MCP2518FD
 *
 * Resets the chip, checks it answers, and configures it. The SPI bus must be
 * initialised (with DMA) by the caller. Installs the GPIO ISR service if it
 * is not installed yet.
 *
 * @return ESP_OK, ESP_ERR_INVALID_ARG, ESP_ERR_NO_MEM, ESP_ERR_NOT_FOUND (no
 *         chip answered), ESP_ERR_NOT_SUPPORTED, or ESP_FAIL
 */
esp_err_t twai_new_node_mcp251xfd(spi_host_device_t bus,
                                  const twai_mcp251xfd_node_config_t *config,
                                  twai_node_handle_t *node_ret);

/** @brief Driver counters, for diagnostics and bring-up. */
typedef struct {
    uint32_t crc_retries;    /**< SPI reads that failed their CRC and retried */
    uint32_t crc_failures;   /**< SPI reads that failed every retry */
    uint32_t write_crc_errs; /**< Writes the chip saw damaged (rewritten) */
    uint32_t uinc_retries;   /**< Single-byte writes refused, sent again */
    uint32_t rx_frames;
    uint32_t rx_overflows; /**< Frames the chip dropped: RX FIFO full */
    uint32_t rx_tail_resyncs;
    uint32_t tx_frames;
    uint32_t tef_stale; /**< Stale transmit events retried (errata) */
    uint32_t tef_resyncs;
    uint32_t ecc_sec;         /**< Damaged RAM words, single-bit only */
    uint32_t ecc_ded;         /**< Damaged RAM words, more than one bit */
    uint32_t rx_ecc_dropped;  /**< Received frames lost to a damaged word */
    uint32_t tx_ecc_repairs;  /**< Frames to send that were written again */
    uint32_t tx_ecc_failures; /**< Gave up on a frame that kept failing */
    uint32_t serr;            /**< System errors (MAB under/overflow) */
    uint32_t mode_restores;
    uint32_t bus_errors;
    uint32_t devid; /**< DEVID register (0 on MCP2517FD) */
} twai_mcp251xfd_stats_t;

esp_err_t twai_mcp251xfd_get_stats(twai_node_handle_t node,
                                   twai_mcp251xfd_stats_t *stats);

#ifdef __cplusplus
}
#endif
