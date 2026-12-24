/*
 * SPDX-FileCopyrightText: 2026 gm0ney
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Two-port bus test for the LILYGO T-2Can-FD: CAN0 (on-chip TWAI) wired to
 * CAN1 (MCP2518FD). Classic CAN only, because CAN0 cannot do FD.
 *
 * THIS TEST TRANSMITS. Nothing else may be on the bus. It first listens for
 * a second without driving the bus, and stops if it hears anything.
 *
 * At each bit rate: every length, standard, extended and remote frames, one
 * at a time in each direction; then a burst each way; then both directions
 * at once, so the ports arbitrate against each other. The last line printed
 * is "MCP251XFD TWO-PORT PASS" or "... FAIL".
 */

#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_mcp251xfd.h"
#include "esp_twai_onchip.h"

static const char *TAG = "two_port";

/* T-2Can-FD wiring (schematic V1.0) */
#define PIN_CAN0_TX 7
#define PIN_CAN0_RX 6
#define PIN_SCK 12
#define PIN_MOSI 11
#define PIN_MISO 13
#define PIN_CS 10
#define PIN_INT 8
#define CAN_SPI SPI2_HOST

#define RING 64 /* frames that may be unconfirmed at once */

typedef struct {
    const char *name;
    twai_node_handle_t node;
    /* transmit side */
    twai_frame_t frames[RING];
    uint8_t data[RING][8];
    uint32_t sent;
    atomic_uint tx_ok, tx_fail;
    /* receive side */
    atomic_uint rx, rx_bad, errors, arb_lost;
    atomic_uint err_bits; /* 1 bit, 2 form, 4 stuff, 8 ack */
    uint32_t first_bad_at, first_bad_id;
} port_t;

static port_t can0 = {.name = "CAN0"}, can1 = {.name = "CAN1"};
static int failures;
static volatile bool listening;

#define CHECK(cond, ...)                                                       \
    do {                                                                       \
        if (!(cond)) {                                                         \
            failures++;                                                        \
            ESP_LOGE(TAG, __VA_ARGS__);                                        \
        }                                                                      \
    } while (0)

/* Frame n of a direction, worked out the same way by sender and receiver.
 * CAN0 sends even identifiers and CAN1 odd ones, so they never collide. */
static void expected(uint32_t n, bool from_can1, twai_frame_header_t *h,
                     uint8_t *data, uint8_t *len) {
    memset(h, 0, sizeof(*h));
    h->ide = (n % 3) == 2;
    h->rtr = (n % 16) == 15;
    h->id = ((n * 2) & (h->ide ? 0x1ffffffe : 0x7fe)) | from_can1;
    if (h->ide) {
        h->id |= 0x15a50000;
    }
    *len = (uint8_t)(n % 9);
    for (int i = 0; i < 8; i++) {
        data[i] = (uint8_t)(n * 31 + i * 7 + from_can1);
    }
}

static bool on_rx(twai_node_handle_t node, const twai_rx_done_event_data_t *e,
                  void *arg) {
    port_t *p = arg;
    uint8_t buf[8], want[8], len;
    twai_frame_t f = {.buffer = buf, .buffer_len = sizeof(buf)};
    if (twai_node_receive_from_isr(node, &f) != ESP_OK) {
        atomic_fetch_add(&p->rx_bad, 1);
        return false;
    }
    uint32_t n = atomic_fetch_add(&p->rx, 1);
    if (listening) {
        return false;
    }
    twai_frame_header_t h;
    expected(n, p == &can0, &h, want, &len);
    if (f.header.id != h.id || f.header.ide != h.ide || f.header.rtr != h.rtr ||
        f.header.dlc != len || (!h.rtr && memcmp(buf, want, len))) {
        if (atomic_fetch_add(&p->rx_bad, 1) == 0) {
            p->first_bad_at = n;
            p->first_bad_id = f.header.id;
        }
    }
    return false;
}

static bool on_tx(twai_node_handle_t node, const twai_tx_done_event_data_t *e,
                  void *arg) {
    port_t *p = arg;
    atomic_fetch_add(e->is_tx_success ? &p->tx_ok : &p->tx_fail, 1);
    return false;
}

static bool on_err(twai_node_handle_t node, const twai_error_event_data_t *e,
                   void *arg) {
    port_t *p = arg;
    unsigned bits =
        (e->err_flags.bit_err ? 1 : 0) | (e->err_flags.form_err ? 2 : 0) |
        (e->err_flags.stuff_err ? 4 : 0) | (e->err_flags.ack_err ? 8 : 0);
    if (bits) {
        atomic_fetch_add(&p->errors, 1);
        atomic_fetch_or(&p->err_bits, bits);
    } else {
        atomic_fetch_add(&p->arb_lost, 1); /* normal when both ports send */
    }
    return false;
}

static const twai_event_callbacks_t callbacks = {
    .on_rx_done = on_rx, .on_tx_done = on_tx, .on_error = on_err};

static void clear(port_t *p) {
    p->sent = 0;
    p->tx_ok = p->tx_fail = p->rx = p->rx_bad = 0;
    p->errors = p->arb_lost = p->err_bits = 0;
}

static void start(port_t *p) {
    clear(p);
    ESP_ERROR_CHECK(
        twai_node_register_event_callbacks(p->node, &callbacks, p));
    ESP_ERROR_CHECK(twai_node_enable(p->node));
}

static void stop(port_t *p) {
    twai_node_disable(p->node);
    ESP_ERROR_CHECK(twai_node_delete(p->node));
    p->node = NULL;
}

static esp_err_t make_can1(uint32_t bitrate, bool listen_only) {
    twai_mcp251xfd_node_config_t cfg = {
        .io_cfg = {.cs_gpio = PIN_CS, .int_gpio = PIN_INT},
        .bit_timing = {.bitrate = bitrate},
        .fail_retry_cnt = -1,
        .tx_queue_depth = 16,
        .task_core = -1,
        .flags.enable_listen_only = listen_only,
    };
    return twai_new_node_mcp251xfd(CAN_SPI, &cfg, &can1.node);
}

static esp_err_t make_can0(uint32_t bitrate) {
    twai_onchip_node_config_t cfg = {
        .io_cfg = {.tx = PIN_CAN0_TX,
                   .rx = PIN_CAN0_RX,
                   .quanta_clk_out = GPIO_NUM_NC,
                   .bus_off_indicator = GPIO_NUM_NC},
        .bit_timing = {.bitrate = bitrate},
        .fail_retry_cnt = -1,
        .tx_queue_depth = 16,
    };
    return twai_new_node_onchip(&cfg, &can0.node);
}

static void describe(port_t *p) {
    twai_node_status_t st = {0};
    twai_node_get_info(p->node, &st, NULL);
    unsigned b = p->err_bits;
    ESP_LOGI(TAG,
             "  %s: sent %" PRIu32 " confirmed %u failed %u | received %u bad "
             "%u | bus errors %u%s%s%s%s arb lost %u | state %d TEC %d REC %d",
             p->name, p->sent, p->tx_ok, p->tx_fail, p->rx, p->rx_bad,
             p->errors, b & 1 ? " bit" : "", b & 2 ? " form/crc" : "",
             b & 4 ? " stuff" : "", b & 8 ? " no-ack" : "", p->arb_lost,
             (int)st.state, (int)st.tx_error_count, (int)st.rx_error_count);
}

static bool wait_for(atomic_uint *v, uint32_t want, int ms) {
    int64_t end = esp_timer_get_time() + ms * 1000LL;
    while (atomic_load(v) < want) {
        if (esp_timer_get_time() > end) {
            return false;
        }
        vTaskDelay(1);
    }
    return true;
}

/* Send one more frame; false if the bus has stopped taking them. */
static bool send(port_t *p) {
    if (p->sent >= RING / 2 &&
        !wait_for(&p->tx_ok, p->sent - RING / 2, 1000)) {
        return false;
    }
    uint32_t n = p->sent;
    twai_frame_t *f = &p->frames[n % RING];
    uint8_t len;
    memset(f, 0, sizeof(*f));
    expected(n, p == &can1, &f->header, p->data[n % RING], &len);
    f->header.dlc = len;
    f->buffer = p->data[n % RING];
    f->buffer_len = f->header.rtr ? 0 : len;
    if (twai_node_transmit(p->node, f, 1000) != ESP_OK) {
        return false;
    }
    p->sent++;
    return true;
}

static void judge(const char *what, port_t *from, port_t *to, uint32_t count) {
    bool ok = wait_for(&to->rx, count, 2000) &&
              wait_for(&from->tx_ok, count, 1000) && from->tx_fail == 0 &&
              to->rx == count && to->rx_bad == 0;
    CHECK(ok, "%s: %s -> %s: %u of %" PRIu32 " arrived, %u bad (first: frame "
              "%" PRIu32 " id 0x%" PRIx32 ")",
          what, from->name, to->name, to->rx, count, to->rx_bad,
          to->first_bad_at, to->first_bad_id);
}

typedef struct {
    port_t *p;
    uint32_t count;
    SemaphoreHandle_t done;
} job_t;

static void sender(void *arg) {
    job_t *j = arg;
    for (uint32_t i = 0; i < j->count && send(j->p); i++) {
    }
    xSemaphoreGive(j->done);
    vTaskDelete(NULL);
}

/* count0 frames from CAN0 and count1 from CAN1, at the same time. */
static bool run(const char *what, uint32_t count0, uint32_t count1,
                bool one_at_a_time) {
    int before = failures;
    clear(&can0);
    clear(&can1);
    int64_t t0 = esp_timer_get_time();
    if (one_at_a_time) {
        port_t *from = count0 ? &can0 : &can1, *to = count0 ? &can1 : &can0;
        for (uint32_t i = 0; i < count0 + count1; i++) {
            if (!send(from) || !wait_for(&to->rx, i + 1, 200)) {
                break;
            }
        }
    } else {
        SemaphoreHandle_t done = xSemaphoreCreateCounting(2, 0);
        job_t a = {&can0, count0, done}, b = {&can1, count1, done};
        xTaskCreatePinnedToCore(sender, "tx0", 4096, &a, 2, NULL, 0);
        xTaskCreatePinnedToCore(sender, "tx1", 4096, &b, 2, NULL, 1);
        xSemaphoreTake(done, portMAX_DELAY);
        xSemaphoreTake(done, portMAX_DELAY);
        vSemaphoreDelete(done);
    }
    if (count0) {
        judge(what, &can0, &can1, count0);
    }
    if (count1) {
        judge(what, &can1, &can0, count1);
    }
    int64_t us = esp_timer_get_time() - t0;
    CHECK(can0.errors == 0 && can1.errors == 0, "%s: bus errors", what);
    ESP_LOGI(TAG, "%s: %s, %" PRIu32 " frames in %" PRId64 " ms", what,
             failures == before ? "ok" : "FAILED", count0 + count1, us / 1000);
    if (failures != before) {
        describe(&can0);
        describe(&can1);
    }
    return failures == before;
}

static bool bus_is_quiet(void) {
    esp_err_t err = make_can1(500000, true);
    CHECK(err == ESP_OK, "create CAN1: %s", esp_err_to_name(err));
    if (err != ESP_OK) {
        return false;
    }
    listening = true;
    start(&can1);
    vTaskDelay(pdMS_TO_TICKS(1000));
    unsigned heard = can1.rx + can1.errors;
    stop(&can1);
    listening = false;
    CHECK(heard == 0, "something else is on this bus (%u frames, %u errors): "
                      "not transmitting",
          can1.rx, can1.errors);
    return heard == 0;
}

static void at_bitrate(uint32_t bitrate, uint32_t burst) {
    ESP_LOGI(TAG, "---- %" PRIu32 " bit/s", bitrate);
    ESP_ERROR_CHECK(make_can0(bitrate));
    ESP_ERROR_CHECK(make_can1(bitrate, false));
    start(&can0);
    start(&can1);
    if (run("single CAN0->CAN1", 144, 0, true) &&
        run("single CAN1->CAN0", 0, 144, true)) {
        run("burst CAN0->CAN1", burst, 0, false);
        run("burst CAN1->CAN0", 0, burst, false);
        run("both at once", burst, burst, false);
    }
    twai_mcp251xfd_stats_t s;
    ESP_ERROR_CHECK(twai_mcp251xfd_get_stats(can1.node, &s));
    ESP_LOGI(TAG,
             "CAN1 stats: rx %" PRIu32 " tx %" PRIu32 " crc_retries %" PRIu32
             " write_crc_errs %" PRIu32 " rx_overflows %" PRIu32
             " tef_stale %" PRIu32 " resyncs %" PRIu32 "/%" PRIu32
             " ecc %" PRIu32 "/%" PRIu32 " serr %" PRIu32
             " mode_restores %" PRIu32,
             s.rx_frames, s.tx_frames, s.crc_retries, s.write_crc_errs,
             s.rx_overflows, s.tef_stale, s.rx_tail_resyncs, s.tef_resyncs,
             s.ecc_sec, s.ecc_ded, s.serr, s.mode_restores);
    CHECK(s.crc_failures == 0 && s.rx_overflows == 0 && s.ecc_ded == 0 &&
              s.rx_tail_resyncs == 0 && s.tef_resyncs == 0,
          "CAN1 driver counters");
    stop(&can0);
    stop(&can1);
}

void app_main(void) {
    /* CAN0's transceiver has no silent pin: keep its TXD recessive. */
    gpio_set_level(PIN_CAN0_TX, 1);
    gpio_set_direction(PIN_CAN0_TX, GPIO_MODE_OUTPUT);
    spi_bus_config_t bus = {
        .sclk_io_num = PIN_SCK,
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 128,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(CAN_SPI, &bus, SPI_DMA_CH_AUTO));

    if (bus_is_quiet()) {
        ESP_LOGI(TAG, "bus is quiet, starting");
        at_bitrate(500000, 2000);
        if (!failures) {
            at_bitrate(125000, 300);
            at_bitrate(250000, 500);
            at_bitrate(1000000, 2000);
        }
    }
    printf("\nMCP251XFD TWO-PORT %s (%d failed checks)\n",
           failures ? "FAIL" : "PASS", failures);
}
