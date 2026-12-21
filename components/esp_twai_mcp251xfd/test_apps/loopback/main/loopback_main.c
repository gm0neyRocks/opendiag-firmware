/*
 * SPDX-FileCopyrightText: 2026 gm0ney
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * MCP2518FD internal-loopback self-test for the LILYGO T-2Can-FD.
 *
 * Every frame sent comes straight back through the chip without touching
 * the CAN pins, so this is safe with the board connected to anything, or
 * nothing. It checks, in order:
 *   1. The chip answers over SPI (CRC reads) and reports its DEVID.
 *   2. Classic CAN: standard, extended, remote and every length 0..8.
 *   3. CAN FD: every FD length up to 64 bytes, with and without BRS.
 *   4. Ordering and throughput: a long burst through the 16-deep software
 *      queue, received in exactly the order sent.
 *   5. Driver counters: no CRC failures, ECC errors or resyncs.
 * The last line printed is "MCP251XFD LOOPBACK PASS" or "... FAIL".
 */

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_mcp251xfd.h"
#include "driver/spi_master.h"

static const char *TAG = "loopback";

/* T-2Can-FD wiring (schematic V1.0) */
#define PIN_SCK 12
#define PIN_MOSI 11
#define PIN_MISO 13
#define PIN_CS 10
#define PIN_INT 8
#define CAN_SPI SPI2_HOST

#define BURST 2000
#define TXQ_DEPTH 16

typedef struct {
    twai_frame_header_t header;
    uint8_t len;
    uint8_t data[64];
} rx_item_t;

static QueueHandle_t rx_queue;
static volatile uint32_t tx_ok, tx_fail, errors;

static bool on_rx(twai_node_handle_t node, const twai_rx_done_event_data_t *e,
                  void *arg) {
    rx_item_t item;
    twai_frame_t f = {.buffer = item.data, .buffer_len = sizeof(item.data)};
    if (twai_node_receive_from_isr(node, &f) == ESP_OK) {
        item.header = f.header;
        item.len = (uint8_t)f.buffer_len;
        BaseType_t woken = pdFALSE;
        xQueueSendFromISR(rx_queue, &item, &woken);
        return woken == pdTRUE;
    }
    return false;
}

static bool on_tx(twai_node_handle_t node, const twai_tx_done_event_data_t *e,
                  void *arg) {
    if (e->is_tx_success) {
        tx_ok++;
    } else {
        tx_fail++;
    }
    return false;
}

static bool on_err(twai_node_handle_t node, const twai_error_event_data_t *e,
                   void *arg) {
    errors++;
    return false;
}

static int failures;

#define CHECK(cond, ...)                                                       \
    do {                                                                       \
        if (!(cond)) {                                                         \
            failures++;                                                        \
            ESP_LOGE(TAG, __VA_ARGS__);                                        \
        }                                                                      \
    } while (0)

static const uint8_t fd_lengths[] = {0, 1, 7, 8, 12, 16, 20, 24, 32, 48, 64};

/* Frames stay alive until on_tx_done: keep them in a ring as deep as the
 * software queue plus the chip FIFO. */
#define RING 64
static twai_frame_t ring[RING];
static uint8_t ring_data[RING][64];

static void send_and_expect(twai_node_handle_t node, int slot, uint32_t id,
                            bool ide, bool rtr, bool fdf, bool brs,
                            uint8_t len) {
    twai_frame_t *f = &ring[slot % RING];
    uint8_t *d = ring_data[slot % RING];
    for (int i = 0; i < len; i++) {
        d[i] = (uint8_t)(id * 31 + i);
    }
    memset(f, 0, sizeof(*f));
    f->header.id = id;
    f->header.ide = ide;
    f->header.rtr = rtr;
    f->header.fdf = fdf;
    f->header.brs = brs;
    f->buffer = d;
    f->buffer_len = rtr ? 0 : len;
    if (rtr) {
        f->header.dlc = len; /* requested length */
    }
    esp_err_t err = twai_node_transmit(node, f, 1000);
    CHECK(err == ESP_OK, "transmit id 0x%" PRIx32 ": %s", id,
          esp_err_to_name(err));

    rx_item_t got;
    if (xQueueReceive(rx_queue, &got, pdMS_TO_TICKS(500)) != pdTRUE) {
        CHECK(false, "id 0x%" PRIx32 " len %u: nothing came back", id, len);
        return;
    }
    CHECK(got.header.id == id && got.header.ide == ide &&
              got.header.rtr == rtr && got.header.fdf == fdf &&
              got.header.brs == brs,
          "id 0x%" PRIx32 ": header came back as id 0x%" PRIx32
          " ide %d rtr %d fdf %d brs %d",
          id, got.header.id, got.header.ide, got.header.rtr, got.header.fdf,
          got.header.brs);
    if (!rtr) {
        CHECK(got.len == len && memcmp(got.data, d, len) == 0,
              "id 0x%" PRIx32 ": %u bytes sent, %u came back or data differs",
              id, len, got.len);
    }
}

static twai_node_handle_t make_node(bool fd) {
    twai_mcp251xfd_node_config_t cfg = {
        .io_cfg = {.cs_gpio = PIN_CS, .int_gpio = PIN_INT},
        .bit_timing = {.bitrate = 500000},
        .data_timing = {.bitrate = fd ? 2000000 : 0},
        .fail_retry_cnt = -1,
        .tx_queue_depth = TXQ_DEPTH,
        .timestamp_resolution_hz = 1000000,
        .task_core = -1,
        .flags.enable_loopback = 1,
    };
    twai_node_handle_t node = NULL;
    esp_err_t err = twai_new_node_mcp251xfd(CAN_SPI, &cfg, &node);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "create node: %s (is the MCP2518FD powered, is INT# on "
                 "GPIO%d?)",
                 esp_err_to_name(err), PIN_INT);
        return NULL;
    }
    twai_event_callbacks_t cbs = {
        .on_rx_done = on_rx, .on_tx_done = on_tx, .on_error = on_err};
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node, &cbs, NULL));
    ESP_ERROR_CHECK(twai_node_enable(node));
    return node;
}

static void run_classic(twai_node_handle_t node, int *slot) {
    ESP_LOGI(TAG, "classic CAN, 500 kbit/s");
    for (uint8_t len = 0; len <= 8; len++) {
        send_and_expect(node, (*slot)++, 0x100 + len, false, false, false,
                        false, len);
        send_and_expect(node, (*slot)++, 0x18daf100 + len, true, false, false,
                        false, len);
    }
    send_and_expect(node, (*slot)++, 0x7df, false, true, false, false, 8);
    send_and_expect(node, (*slot)++, 0x7ff, false, false, false, false, 8);
    send_and_expect(node, (*slot)++, 0x1fffffff, true, false, false, false, 8);
}

static void run_fd(twai_node_handle_t node, int *slot) {
    ESP_LOGI(TAG, "CAN FD, 500 kbit/s / 2 Mbit/s");
    for (size_t i = 0; i < sizeof(fd_lengths); i++) {
        send_and_expect(node, (*slot)++, 0x200 + i, false, false, true, false,
                        fd_lengths[i]);
        send_and_expect(node, (*slot)++, 0x1abcde00 + i, true, false, true,
                        true, fd_lengths[i]);
    }
}

static void run_burst(twai_node_handle_t node, bool fd) {
    ESP_LOGI(TAG, "burst of %d frames", BURST);
    uint32_t ok_before = tx_ok;
    int64_t t0 = esp_timer_get_time();
    int next_rx = 0;
    for (int i = 0; i < BURST; i++) {
        twai_frame_t *f = &ring[i % RING];
        /* The ring slot is free once more than RING - TXQ_DEPTH - FIFO
         * frames have come back; pace on received frames. */
        while (i - next_rx >= RING / 2) {
            rx_item_t got;
            if (xQueueReceive(rx_queue, &got, pdMS_TO_TICKS(500)) != pdTRUE) {
                CHECK(false, "burst stalled at %d sent, %d received", i,
                      next_rx);
                return;
            }
            CHECK(got.header.id == (uint32_t)(next_rx & 0x7ff),
                  "burst: expected id 0x%x, got 0x%" PRIx32, next_rx & 0x7ff,
                  got.header.id);
            next_rx++;
        }
        uint8_t len = fd ? 64 : 8;
        memset(ring_data[i % RING], i, len);
        memset(f, 0, sizeof(*f));
        f->header.id = i & 0x7ff;
        f->header.fdf = fd;
        f->header.brs = fd;
        f->buffer = ring_data[i % RING];
        f->buffer_len = len;
        CHECK(twai_node_transmit(node, f, 1000) == ESP_OK, "burst tx %d", i);
    }
    while (next_rx < BURST) {
        rx_item_t got;
        if (xQueueReceive(rx_queue, &got, pdMS_TO_TICKS(500)) != pdTRUE) {
            CHECK(false, "burst: %d of %d came back", next_rx, BURST);
            return;
        }
        CHECK(got.header.id == (uint32_t)(next_rx & 0x7ff),
              "burst: expected id 0x%x, got 0x%" PRIx32, next_rx & 0x7ff,
              got.header.id);
        next_rx++;
    }
    CHECK(twai_node_transmit_wait_all_done(node, 1000) == ESP_OK,
          "wait_all_done timed out");
    int64_t us = esp_timer_get_time() - t0;
    ESP_LOGI(TAG, "%d frames in %" PRId64 " ms (%.0f frames/s)", BURST,
             us / 1000, BURST * 1e6 / (double)us);
    CHECK(tx_ok - ok_before == BURST, "tx done %" PRIu32 " of %d",
          tx_ok - ok_before, BURST);
}

static void report(twai_node_handle_t node) {
    twai_mcp251xfd_stats_t s;
    ESP_ERROR_CHECK(twai_mcp251xfd_get_stats(node, &s));
    ESP_LOGI(TAG,
             "stats: rx %" PRIu32 " tx %" PRIu32 " crc_retries %" PRIu32
             " crc_failures %" PRIu32 " write_crc_errs %" PRIu32
             " uinc_retries %" PRIu32 " rx_overflows %" PRIu32
             " tef_stale %" PRIu32 " resyncs %" PRIu32 "/%" PRIu32
             " ecc %" PRIu32 "/%" PRIu32 " serr %" PRIu32
             " mode_restores %" PRIu32,
             s.rx_frames, s.tx_frames, s.crc_retries, s.crc_failures,
             s.write_crc_errs, s.uinc_retries, s.rx_overflows, s.tef_stale,
             s.rx_tail_resyncs, s.tef_resyncs, s.ecc_sec, s.ecc_ded, s.serr,
             s.mode_restores);
    CHECK(s.crc_failures == 0, "SPI reads failed their CRC every retry");
    CHECK(s.ecc_ded == 0, "RAM double-bit errors");
    CHECK(s.rx_overflows == 0, "receive FIFO overflowed");
    CHECK(s.rx_tail_resyncs == 0 && s.tef_resyncs == 0, "FIFO resyncs");
    /* Retries are tolerated but worth knowing about: they point at signal
     * integrity on the SPI lines. */
    if (s.crc_retries || s.write_crc_errs || s.uinc_retries) {
        ESP_LOGW(TAG, "SPI needed retries: check the wiring or lower the "
                      "SPI clock");
    }
}

void app_main(void) {
    rx_queue = xQueueCreate(64, sizeof(rx_item_t));
    spi_bus_config_t bus = {
        .sclk_io_num = PIN_SCK,
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 128,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(CAN_SPI, &bus, SPI_DMA_CH_AUTO));

    for (int pass = 0; pass < 2; pass++) {
        bool fd = pass == 1;
        twai_node_handle_t node = make_node(fd);
        if (!node) {
            failures++;
            break;
        }
        int slot = 0;
        run_classic(node, &slot);
        if (fd) {
            run_fd(node, &slot);
        }
        run_burst(node, fd);
        report(node);
        CHECK(tx_fail == 0, "%" PRIu32 " transmissions failed", tx_fail);
        CHECK(errors == 0, "%" PRIu32 " bus errors in loopback", errors);
        ESP_ERROR_CHECK(twai_node_disable(node));
        ESP_ERROR_CHECK(twai_node_delete(node));
        tx_ok = tx_fail = errors = 0;
        xQueueReset(rx_queue);
    }

    printf("\nMCP251XFD LOOPBACK %s (%d failed checks)\n",
           failures ? "FAIL" : "PASS", failures);
}
