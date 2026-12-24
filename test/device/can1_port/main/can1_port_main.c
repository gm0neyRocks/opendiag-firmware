/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * Bench test: the firmware's own CAN layer on a LILYGO T-2Can-FD with CAN0
 * wired to CAN1. First CAN1 alone, CAN0 driven directly as the other end; then
 * both ports through the layer at once; then CAN FD on CAN1 inside the chip,
 * because CAN0 cannot receive it.
 *
 * THIS TEST TRANSMITS, and jams the bus on purpose to force a bus-off. Never
 * run it connected to a vehicle. It listens first and stops if it hears
 * anything. The last line printed is "CAN1 PORT BENCH PASS" or "... FAIL".
 */
#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_mcp251xfd.h"
#include "esp_twai_onchip.h"
#include "bus_tx.h"
#include "can_bus.h"
#include "driver/gpio.h"
#include "pinout.h"

static const char *TAG = "bench";
static int failures;

#define CHECK(cond, ...)                                                       \
    do {                                                                       \
        if (!(cond)) {                                                         \
            failures++;                                                        \
            ESP_LOGE(TAG, __VA_ARGS__);                                        \
        }                                                                      \
    } while (0)

/* The other end: CAN0, driven directly. */
static twai_node_handle_t peer;
static atomic_uint peer_rx, peer_bad, peer_tx_ok, peer_no_ack;

static bool peer_on_rx(twai_node_handle_t n, const twai_rx_done_event_data_t *e,
                       void *arg) {
    uint8_t b[8];
    twai_frame_t f = {.buffer = b, .buffer_len = 8};
    if (twai_node_receive_from_isr(n, &f) != ESP_OK)
        return false;
    uint32_t i = atomic_fetch_add(&peer_rx, 1), got;
    memcpy(&got, b, 4);
    if (got != i || f.header.id != 0x100 + (i & 0xff) || f.header.dlc != 8)
        atomic_fetch_add(&peer_bad, 1);
    return false;
}
static bool peer_on_tx(twai_node_handle_t n, const twai_tx_done_event_data_t *e,
                       void *arg) {
    if (e->is_tx_success)
        atomic_fetch_add(&peer_tx_ok, 1);
    return false;
}
static bool peer_on_error(twai_node_handle_t n,
                          const twai_error_event_data_t *e, void *arg) {
    if (e->err_flags.ack_err)
        atomic_fetch_add(&peer_no_ack, 1);
    return false;
}

/* After the port under test is open: opening it takes the CAN0 pad. */
static void peer_start(uint32_t bitrate) {
    twai_onchip_node_config_t cfg = {
        .io_cfg = {.tx = PIN_CAN0_TX,
                   .rx = PIN_CAN0_RX,
                   .quanta_clk_out = GPIO_NUM_NC,
                   .bus_off_indicator = GPIO_NUM_NC},
        .bit_timing = {.bitrate = bitrate},
        .fail_retry_cnt = -1,
        .tx_queue_depth = 16,
    };
    const twai_event_callbacks_t cbs = {.on_rx_done = peer_on_rx,
                                        .on_tx_done = peer_on_tx,
                                        .on_error = peer_on_error};
    peer_rx = peer_bad = peer_tx_ok = peer_no_ack = 0;
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg, &peer));
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(peer, &cbs, NULL));
    ESP_ERROR_CHECK(twai_node_enable(peer));
}
static void peer_stop(void) {
    twai_node_disable(peer);
    ESP_ERROR_CHECK(twai_node_delete(peer));
    gpio_reset_pin(PIN_CAN0_TX);
    gpio_set_level(PIN_CAN0_TX, 1);
    gpio_set_direction(PIN_CAN0_TX, GPIO_MODE_OUTPUT);
}

static bool open_can1(uint32_t bitrate, bool listen_only, bool manual) {
    const bus_cfg_t cfg = {.bitrate = bitrate,
                           .listen_only = listen_only,
                           .manual_recovery = manual};
    esp_err_t err = can1_bus_ops.open(&cfg);
    CHECK(err == ESP_OK, "open CAN1: %s", esp_err_to_name(err));
    return err == ESP_OK;
}
static void close_can1(const char *when) {
    esp_err_t err = can1_bus_ops.close();
    CHECK(err == ESP_OK, "close %s: %s", when, esp_err_to_name(err));
}

static uint32_t next_tx;
static void fill(bus_msg_t *m, uint8_t *data) {
    memset(data, 0xa5, 8);
    memcpy(data, &next_tx, 4);
    memset(m, 0, sizeof(*m));
    m->data = data;
    m->len = 8;
    m->id = 0x100 + (next_tx & 0xff);
    next_tx++;
}

static void send_tests(void) {
    uint8_t data[BUS_TX_TRAIN_MAX][8];
    bus_msg_t m[BUS_TX_TRAIN_MAX];
    next_tx = 0;
    for (int i = 0; i < 200; i++) {
        fill(&m[0], data[0]);
        int rc = can1_bus_ops.send(&m[0], BUS_TX_WAIT_DONE);
        CHECK(rc == 0, "send %d: %d", i, rc);
        if (rc)
            return;
    }
    int64_t t0 = esp_timer_get_time();
    for (int t = 0; t < 50; t++) {
        bus_tx_train_t train;
        for (unsigned i = 0; i < BUS_TX_TRAIN_MAX; i++)
            fill(&m[i], data[i]);
        int rc = can1_bus_ops.send_train(m, BUS_TX_TRAIN_MAX, NULL, &train);
        CHECK(rc == 0 && train.sent == BUS_TX_TRAIN_MAX,
              "train %d: rc %d, %u sent", t, rc, train.sent);
        if (rc)
            return;
    }
    int64_t ms = (esp_timer_get_time() - t0) / 1000;
    vTaskDelay(pdMS_TO_TICKS(20));
    CHECK(peer_rx == next_tx && peer_bad == 0,
          "CAN0 got %u of %" PRIu32 ", %u bad", peer_rx, next_tx, peer_bad);
    ESP_LOGI(TAG, "send: 200 single, 50 trains of 32 in %" PRId64 " ms", ms);
}

#define RX_FRAMES 2000
static void peer_sender(void *arg) {
    static twai_frame_t f[32];
    static uint8_t d[32][8];
    for (uint32_t i = 0; i < RX_FRAMES; i++) {
        while (i - peer_tx_ok >= 24)
            vTaskDelay(1);
        twai_frame_t *x = &f[i % 32];
        memset(x, 0, sizeof(*x));
        memcpy(d[i % 32], &i, 4);
        x->header.id = 0x200 + (i & 0xff);
        x->header.dlc = 8;
        x->buffer = d[i % 32];
        x->buffer_len = 8;
        if (twai_node_transmit(peer, x, 1000) != ESP_OK)
            break;
    }
    vTaskDelete(NULL);
}
static void receive_test(void) {
    xTaskCreate(peer_sender, "peer", 4096, NULL, 4, NULL);
    uint32_t bad = 0, got = 0, back = 0, last = 0;
    for (; got < RX_FRAMES; got++) {
        uint8_t data[8];
        uint32_t n;
        bus_msg_t m = {.data = data, .cap = sizeof(data)};
        int rc = can1_bus_ops.recv(&m, pdMS_TO_TICKS(500));
        if (rc != 8)
            break;
        memcpy(&n, data, 4);
        bad += n != got || m.id != 0x200 + (got & 0xff) || m.status != 0;
        back += got && (int32_t)(m.timestamp_us - last) < 0;
        last = m.timestamp_us;
    }
    CHECK(got == RX_FRAMES && !bad && !back,
          "received %" PRIu32 " of %d, %" PRIu32 " bad, %" PRIu32
          " timestamps ran back",
          got, RX_FRAMES, bad, back);
    ESP_LOGI(TAG, "receive: %" PRIu32 " frames", got);
}

/* Listen-only means no acknowledgement: CAN0, alone with it, gets none. */
static void listen_only_test(void) {
    if (!open_can1(500000, true, false))
        return;
    uint8_t data[8] = {0};
    bus_msg_t m = {.data = data, .len = 8, .id = 0x123};
    CHECK(can1_bus_ops.send(&m, 0) == BUS_ERR_TX_FAILED, "listen-only sent");
    peer_start(500000);
    static uint8_t d[8];
    static twai_frame_t f = {.header.id = 0x321, .buffer = d, .buffer_len = 8};
    twai_node_transmit(peer, &f, 100);
    vTaskDelay(pdMS_TO_TICKS(50));
    CHECK(peer_tx_ok == 0 && peer_no_ack > 0 && peer_rx == 0,
          "listen-only port answered: %u acknowledged, %u ACK errors, %u "
          "frames",
          peer_tx_ok, peer_no_ack, peer_rx);
    ESP_LOGI(TAG, "listen-only: %u ACK errors at the sender", peer_no_ack);
    peer_stop();
    close_can1("listen-only");
}

/* 25 us dominant in every 100: destroys every frame, but leaves enough idle
 * for the next attempt, so the transmit error counter climbs to bus-off. */
static void jam(int ms) {
    for (int i = 0; i < ms * 10; i++) {
        gpio_set_level(PIN_CAN0_TX, 0);
        esp_rom_delay_us(25);
        gpio_set_level(PIN_CAN0_TX, 1);
        esp_rom_delay_us(75);
    }
}
static void bus_off_test(bool manual) {
    if (!open_can1(500000, false, manual))
        return;
    uint8_t data[8];
    bus_msg_t m;
    next_tx = 0;
    fill(&m, data);
    CHECK(can1_bus_ops.send(&m, 0) == 0, "send before the jam");
    jam(50);
    if (manual) {
        bus_msg_t r = {.data = data, .cap = 8};
        int rc = can1_bus_ops.recv(&r, 0);
        CHECK(rc == 0 && r.status == BUS_RX_LINK_DOWN,
              "no bus-off reported: rc %d status 0x%x", rc, r.status);
        close_can1("while bus-off");
        if (!open_can1(500000, false, false))
            return;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    peer_start(500000);
    vTaskDelay(pdMS_TO_TICKS(20));
    unsigned before = peer_rx;
    fill(&m, data);
    int rc = can1_bus_ops.send(&m, BUS_TX_WAIT_DONE);
    CHECK(rc == 0, "send after bus-off: %d", rc);
    vTaskDelay(pdMS_TO_TICKS(5));
    CHECK(peer_rx > before, "nothing arrived after bus-off");
    ESP_LOGI(TAG, "bus-off, %s: working again",
             manual ? "closed and reopened" : "recovered by itself");
    peer_stop();
    close_can1("after bus-off");
}

static bool quiet(void) {
    if (!open_can1(500000, true, false))
        return false;
    uint8_t data[8];
    bus_msg_t m = {.data = data, .cap = 8};
    bool heard = can1_bus_ops.recv(&m, pdMS_TO_TICKS(1000)) >= 0;
    close_can1("quiet check");
    CHECK(!heard, "something else is on this bus: not transmitting");
    return !heard;
}

/* ---- Both ports through the layer, each sending to the other at once ---- */

#define BOTH_FRAMES 3000
static atomic_uint senders;
typedef struct {
    const bus_ops_t *ops;
    uint32_t id;
    unsigned refused;
} sender_t;
static void port_sender(void *arg) {
    sender_t *s = arg;
    for (uint32_t i = 0; i < BOTH_FRAMES; i++) {
        uint8_t d[8] = {0};
        memcpy(d, &i, 4);
        bus_msg_t m = {.data = d, .len = 8, .id = s->id};
        if (s->ops->send(&m, 0) != 0)
            s->refused++;
    }
    atomic_fetch_sub(&senders, 1);
    vTaskDelete(NULL);
}
static void both_ports_test(uint32_t bitrate) {
    const bus_cfg_t c0 = {.bitrate = bitrate};
    const bus_cfg_t c1 = {.bitrate = bitrate, .data_bitrate = 2000000};
    static sender_t s[2];
    s[0] = (sender_t){.ops = &can_bus_ops, .id = 0x300};
    s[1] = (sender_t){.ops = &can1_bus_ops, .id = 0x301};
    CHECK(can_bus_ops.open(&c0) == ESP_OK, "open CAN0");
    CHECK(can1_bus_ops.open(&c1) == ESP_OK, "open CAN1 with FD");
    senders = 2;
    int64_t t0 = esp_timer_get_time();
    xTaskCreate(port_sender, "s0", 4096, &s[0], 4, NULL);
    xTaskCreate(port_sender, "s1", 4096, &s[1], 4, NULL);
    unsigned got[2] = {0}, bad[2] = {0};
    int64_t last = esp_timer_get_time();
    while (esp_timer_get_time() - last < 300000) {
        bool any = false;
        for (int p = 0; p < 2; p++) {
            uint8_t d[64];
            uint32_t n;
            bus_msg_t m = {.data = d, .cap = sizeof(d)};
            while (s[p].ops->recv(&m, 0) == 8) {
                memcpy(&n, d, 4);
                bad[p] += n != got[p] || m.id != s[1 - p].id || m.status;
                got[p]++;
                any = true;
            }
        }
        if (any)
            last = esp_timer_get_time();
        else
            vTaskDelay(1);
    }
    for (int p = 0; p < 2; p++)
        CHECK(got[p] == BOTH_FRAMES && !bad[p] && !s[p].refused,
              "CAN%d received %u of %d, %u bad; %u sends refused", p, got[p],
              BOTH_FRAMES, bad[p], s[p].refused);
    ESP_LOGI(TAG, "both ports at %" PRIu32 ": %u + %u frames in %" PRId64 " ms",
             bitrate, got[0], got[1], (last - t0) / 1000);
    can_print_stat();
    CHECK(can_bus_ops.close() == ESP_OK, "close CAN0");
    close_can1("after both ports");
}

/* ---- CAN FD, inside the controller ---- */

static const uint32_t fd_rates[] = {1000000, 2000000, 4000000, 5000000};
static bool loopback;
esp_err_t
__real_twai_new_node_mcp251xfd(spi_host_device_t host,
                               const twai_mcp251xfd_node_config_t *cfg,
                               twai_node_handle_t *node);
esp_err_t
__wrap_twai_new_node_mcp251xfd(spi_host_device_t host,
                               const twai_mcp251xfd_node_config_t *cfg,
                               twai_node_handle_t *node) {
    twai_mcp251xfd_node_config_t c = *cfg;
    c.flags.enable_loopback |= loopback;
    return __real_twai_new_node_mcp251xfd(host, &c, node);
}
static void fd_test(uint32_t data_rate) {
    static const uint8_t lens[] = {0, 1, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    const bus_cfg_t cfg = {.bitrate = 500000, .data_bitrate = data_rate};
    loopback = true;
    esp_err_t err = can1_bus_ops.open(&cfg);
    loopback = false;
    CHECK(err == ESP_OK, "open FD %" PRIu32 ": %s", data_rate,
          esp_err_to_name(err));
    if (err != ESP_OK)
        return;
    unsigned good = 0, total = 0;
    for (int round = 0; round < 50; round++) {
        for (size_t i = 0; i < sizeof(lens); i++, total++) {
            uint8_t out[64], in[64];
            for (int b = 0; b < 64; b++)
                out[b] = (uint8_t)(b * 7 + total);
            uint8_t fd = BUS_FD_FRAME | (total & 1 ? BUS_FD_BRS : 0);
            bus_msg_t m = {
                .data = out, .len = lens[i], .id = 0x400 + i, .fd = fd};
            if (can1_bus_ops.send(&m, 0) != 0)
                continue;
            bus_msg_t r = {.data = in, .cap = sizeof(in)};
            int rc = can1_bus_ops.recv(&r, pdMS_TO_TICKS(100));
            good += rc == lens[i] && r.len == lens[i] && r.id == m.id &&
                    r.fd == fd && !r.status && !memcmp(in, out, lens[i]);
        }
    }
    CHECK(good == total, "FD %" PRIu32 ": %u of %u frames", data_rate, good,
          total);
    ESP_LOGI(TAG, "FD at %" PRIu32 ": %u of %u frames, 0 to 64 bytes",
             data_rate, good, total);
    close_can1("after FD");
}

static void bench(void *arg) {
    static const uint32_t rates[] = {500000, 1000000, 250000, 125000};
    can_bus_quiet();
    if (quiet()) {
        for (size_t i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
            ESP_LOGI(TAG, "---- %" PRIu32 " bit/s", rates[i]);
            if (!open_can1(rates[i], false, false))
                break;
            peer_start(rates[i]);
            send_tests();
            receive_test();
            peer_stop();
            close_can1("after traffic");
        }
        listen_only_test();
        bus_off_test(true);
        bus_off_test(false);
        both_ports_test(500000);
        both_ports_test(1000000);
        for (size_t i = 0; i < sizeof(fd_rates) / sizeof(fd_rates[0]); i++)
            fd_test(fd_rates[i]);
    }
    printf("\nCAN1 PORT BENCH %s (%d failed checks)\n",
           failures ? "FAIL" : "PASS", failures);
    vTaskDelete(NULL);
}

void app_main(void) {
    /* The priority and affinity of the task that reads CAN in the firmware
     * (vif_link). From app_main's own, CAN1's worker would starve it. */
    xTaskCreate(bench, "bench", 8192, NULL, 5, NULL);
}
