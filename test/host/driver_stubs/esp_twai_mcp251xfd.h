/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once
#include "esp_twai.h"
#include "driver/spi_master.h"
#define TWAI_MCP251XFD_TX_FIFO_DEPTH 16
typedef struct {
    struct {
        int cs_gpio, int_gpio;
    } io_cfg;
    struct {
        uint32_t bitrate;
        uint16_t sp_permill;
    } bit_timing;
    int fail_retry_cnt;
    uint32_t tx_queue_depth;
    int task_core;
    struct {
        uint32_t enable_listen_only : 1;
    } flags;
} twai_mcp251xfd_node_config_t;
esp_err_t twai_new_node_mcp251xfd(spi_host_device_t bus,
                                  const twai_mcp251xfd_node_config_t *cfg,
                                  twai_node_handle_t *node);
