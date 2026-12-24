/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * The CAN driver on a board whose CAN1 has a controller of its own, an
 * MCP251xFD (test/host/fixtures/board_can1_mcp251xfd). The two ports are then
 * independent: both open at once, each with its own queues, and CAN1 carries
 * CAN FD.
 */
#include <string.h>
#include "esp_twai_mcp251xfd.h"
#include "esp_twai_onchip.h"
#include "bus_tx.h"
#include "can_bus.h"
#include "driver/gpio.h"
#include "driver_rtos.h"
#include "fake_gpio.h"
#include "pinout.h"
#include "td_test.h"

/* Frames the driver holds: its queue plus the chip's FIFO. */
#define CAPACITY (4 + TWAI_MCP251XFD_TX_FIFO_DEPTH)

/* One per controller: [0] the TWAI, [1] the MCP251xFD. */
static struct fake_node {
    int created, deletes;
    bool live, enabled;
    twai_event_callbacks_t cb;
    void *ctx;
    const twai_frame_t *held[CAPACITY];
    int nheld, completed, fail_frame, most_held, last_wait_ms;
    bool full; /* the bus takes nothing */
    twai_frame_t sent;
    size_t sent_len;
    uint8_t sent_data[64];
    const twai_frame_t *arriving;
} nodes[2];
static int spi_inits;
static esp_err_t can1_result;
static twai_mcp251xfd_node_config_t can1_cfg;
static int can0_tx_level;

static struct fake_node *of(twai_node_handle_t node) {
    TEST_ASSERT((void *)node == &nodes[0] || (void *)node == &nodes[1]);
    return (struct fake_node *)node;
}
static esp_err_t create(struct fake_node *n, twai_node_handle_t *node) {
    TEST_ASSERT_FALSE(n->live);
    n->created++;
    n->live = true;
    *node = (twai_node_handle_t)n;
    return ESP_OK;
}

esp_err_t gpio_set_level(gpio_num_t pin, uint32_t value) {
    if (pin == PIN_CAN0_TX)
        can0_tx_level = (int)value;
    return ESP_OK;
}
esp_err_t spi_bus_initialize(spi_host_device_t host,
                             const spi_bus_config_t *cfg, int dma) {
    TEST_ASSERT_EQUAL_INT(PIN_CAN1_SCK, cfg->sclk_io_num);
    TEST_ASSERT_EQUAL_INT(PIN_CAN1_MOSI, cfg->mosi_io_num);
    TEST_ASSERT_EQUAL_INT(PIN_CAN1_MISO, cfg->miso_io_num);
    spi_inits++;
    return ESP_OK;
}
esp_err_t twai_new_node_onchip(const twai_onchip_node_config_t *cfg,
                               twai_node_handle_t *node) {
    return create(&nodes[0], node);
}
esp_err_t twai_new_node_mcp251xfd(spi_host_device_t bus,
                                  const twai_mcp251xfd_node_config_t *cfg,
                                  twai_node_handle_t *node) {
    TEST_ASSERT_EQUAL_INT(1, spi_inits);
    if (can1_result)
        return can1_result;
    can1_cfg = *cfg;
    return create(&nodes[1], node);
}
esp_err_t twai_mcp251xfd_get_stats(twai_node_handle_t node,
                                   twai_mcp251xfd_stats_t *stats) {
    TEST_ASSERT(of(node) == &nodes[1]);
    memset(stats, 0, sizeof(*stats));
    return ESP_OK;
}
esp_err_t twai_node_register_event_callbacks(twai_node_handle_t node,
                                             const twai_event_callbacks_t *cb,
                                             void *arg) {
    of(node)->cb = *cb;
    of(node)->ctx = arg;
    return ESP_OK;
}
esp_err_t twai_node_enable(twai_node_handle_t node) {
    of(node)->enabled = true;
    return ESP_OK;
}
esp_err_t twai_node_disable(twai_node_handle_t node) {
    of(node)->enabled = false;
    return ESP_OK;
}
esp_err_t twai_node_delete(twai_node_handle_t node) {
    struct fake_node *n = of(node);
    TEST_ASSERT_TRUE(n->live);
    TEST_ASSERT_FALSE(n->enabled);
    n->live = false;
    n->deletes++;
    return ESP_OK;
}
esp_err_t twai_node_recover(twai_node_handle_t node) { return ESP_OK; }
static void complete_oldest(struct fake_node *n) {
    twai_tx_done_event_data_t e = {.is_tx_success =
                                       n->completed != n->fail_frame,
                                   .done_tx_frame = n->held[0]};
    n->completed++;
    memmove(n->held, n->held + 1, --n->nheld * sizeof(n->held[0]));
    n->cb.on_tx_done((twai_node_handle_t)n, &e, n->ctx);
}
esp_err_t twai_node_transmit(twai_node_handle_t node, const twai_frame_t *frame,
                             int ms) {
    struct fake_node *n = of(node);
    TEST_ASSERT_TRUE(n->enabled);
    n->last_wait_ms = ms;
    if (n->full)
        return ESP_ERR_TIMEOUT;
    if (n->nheld == CAPACITY)
        complete_oldest(n);
    for (int i = 0; i < n->nheld; i++)
        TEST_ASSERT(n->held[i] != frame); /* reused while still in flight */
    n->held[n->nheld++] = frame;
    if (n->nheld > n->most_held)
        n->most_held = n->nheld;
    n->sent = *frame;
    n->sent_len = frame->buffer_len;
    TEST_ASSERT(frame->buffer_len <= sizeof(n->sent_data));
    memcpy(n->sent_data, frame->buffer, frame->buffer_len);
    return ESP_OK;
}
esp_err_t twai_node_transmit_wait_all_done(twai_node_handle_t node, int ms) {
    while (of(node)->nheld)
        complete_oldest(of(node));
    return ESP_OK;
}
esp_err_t twai_node_receive_from_isr(twai_node_handle_t node,
                                     twai_frame_t *frame) {
    const twai_frame_t *in = of(node)->arriving;
    if (!in)
        return ESP_FAIL;
    /* Like the drivers: never past the buffer it was given. */
    TEST_ASSERT(in->buffer_len <= frame->buffer_len);
    frame->header = in->header;
    frame->buffer_len = in->buffer_len;
    memcpy(frame->buffer, in->buffer, in->buffer_len);
    return ESP_OK;
}
esp_err_t twai_node_get_info(twai_node_handle_t node,
                             twai_node_status_t *status,
                             twai_node_record_t *record) {
    if (status) {
        memset(status, 0, sizeof(*status));
        status->state =
            of(node)->enabled ? TWAI_ERROR_ACTIVE : TWAI_ERROR_BUS_OFF;
    }
    if (record)
        memset(record, 0, sizeof(*record));
    return ESP_OK;
}

/* A frame comes in on @p n. */
static void arrive(struct fake_node *n, uint32_t id, uint8_t *data, size_t len,
                   bool fd, bool brs) {
    twai_frame_t f = {.buffer = data, .buffer_len = len};
    f.header.id = id;
    f.header.fdf = fd;
    f.header.brs = brs;
    f.header.dlc = fd ? 0 : len;
    n->arriving = &f;
    twai_rx_done_event_data_t e = {0};
    n->cb.on_rx_done((twai_node_handle_t)n, &e, n->ctx);
    n->arriving = NULL;
}

static bus_msg_t message(uint32_t id, uint8_t *data, uint16_t len, uint8_t fd) {
    bus_msg_t m = {.data = data, .cap = len, .len = len, .id = id, .fd = fd};
    return m;
}

void td_setup(void) {
    driver_rtos_reset();
    fake_gpio_reset();
    memset(nodes, 0, sizeof(nodes));
    nodes[0].fail_frame = nodes[1].fail_frame = -1;
    can1_result = ESP_OK;
    can0_tx_level = -1;
    driver_exit_on_wait = true;
    driver_max_workers = 2;
}
void td_teardown(void) {
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.close());
    TEST_ASSERT_EQUAL_INT(ESP_OK, can1_bus_ops.close());
    TEST_ASSERT_FALSE(nodes[0].live || nodes[1].live);
    TEST_ASSERT_EQUAL_INT(0, driver_live_objects);
}

static const bus_cfg_t classic = {.bitrate = 500000};
static const bus_cfg_t fd_2m = {.bitrate = 500000, .data_bitrate = 2000000};

TEST(both_ports_open_at_once_and_close_independently) {
    const bus_cfg_t slow = {.bitrate = 250000};
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&classic));
    TEST_ASSERT_EQUAL_INT(0, nodes[1].created);
    TEST_ASSERT_EQUAL_INT(ESP_OK, can1_bus_ops.open(&slow));
    TEST_ASSERT_TRUE(nodes[0].enabled && nodes[1].enabled);
    TEST_ASSERT_EQUAL_INT(250000, can1_cfg.bit_timing.bitrate);
    TEST_ASSERT_EQUAL_INT(0, can1_cfg.data_timing.bitrate);
    TEST_ASSERT_EQUAL_INT(PIN_CAN1_CS, can1_cfg.io_cfg.cs_gpio);
    TEST_ASSERT_EQUAL_INT(PIN_CAN1_INT, can1_cfg.io_cfg.int_gpio);
    TEST_ASSERT_FALSE(can1_cfg.flags.enable_listen_only);
    can_print_stat();

    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.close());
    TEST_ASSERT_TRUE(nodes[1].enabled);
    uint8_t byte = 0;
    bus_msg_t msg = message(0x123, &byte, 1, 0);
    TEST_ASSERT_EQUAL_INT(0, can1_bus_ops.send(&msg, BUS_TX_WAIT_DONE));
    TEST_ASSERT_EQUAL_INT(1, nodes[1].completed);
    TEST_ASSERT_EQUAL_INT(0, nodes[0].completed);
}

TEST(each_port_receives_its_own_frames) {
    uint8_t a[] = {0xA0}, b[] = {0xB0, 0xB1}, buf[64];
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&classic));
    TEST_ASSERT_EQUAL_INT(ESP_OK, can1_bus_ops.open(&fd_2m));
    arrive(&nodes[0], 0x100, a, 1, false, false);
    arrive(&nodes[1], 0x200, b, 2, false, false);
    bus_msg_t m = {.data = buf, .cap = sizeof(buf)};
    TEST_ASSERT_EQUAL_INT(2, can1_bus_ops.recv(&m, 0));
    TEST_ASSERT_EQUAL_INT(0x200, m.id);
    TEST_ASSERT_EQUAL_INT(0, m.fd);
    TEST_ASSERT_EQUAL_INT(1, can_bus_ops.recv(&m, 0));
    TEST_ASSERT_EQUAL_INT(0x100, m.id);
    TEST_ASSERT_EQUAL_INT(0xA0, buf[0]);
    TEST_ASSERT(can_bus_ops.recv(&m, 0) < 0);
    TEST_ASSERT(can1_bus_ops.recv(&m, 0) < 0);
}

TEST(can1_carries_fd_frames_both_ways) {
    uint8_t data[64], buf[64];
    for (int i = 0; i < 64; i++)
        data[i] = (uint8_t)(i * 3);
    TEST_ASSERT_EQUAL_INT(ESP_OK, can1_bus_ops.open(&fd_2m));
    TEST_ASSERT_EQUAL_INT(2000000, can1_cfg.data_timing.bitrate);

    bus_msg_t msg = message(0x321, data, 64, BUS_FD_FRAME | BUS_FD_BRS);
    TEST_ASSERT_EQUAL_INT(0, can1_bus_ops.send(&msg, 0));
    TEST_ASSERT_TRUE(nodes[1].sent.header.fdf && nodes[1].sent.header.brs);
    TEST_ASSERT_EQUAL_INT(64, nodes[1].sent_len);
    TEST_ASSERT_EQUAL_INT(0, memcmp(data, nodes[1].sent_data, 64));

    msg = message(0x321, data, 12, BUS_FD_FRAME);
    TEST_ASSERT_EQUAL_INT(0, can1_bus_ops.send(&msg, 0));
    TEST_ASSERT_TRUE(nodes[1].sent.header.fdf && !nodes[1].sent.header.brs);

    arrive(&nodes[1], 0x55, data, 64, true, true);
    bus_msg_t m = {.data = buf, .cap = sizeof(buf)};
    TEST_ASSERT_EQUAL_INT(64, can1_bus_ops.recv(&m, 0));
    TEST_ASSERT_EQUAL_INT(64, m.len);
    TEST_ASSERT_EQUAL_INT(BUS_FD_FRAME | BUS_FD_BRS, m.fd);
    TEST_ASSERT_EQUAL_INT(0, memcmp(data, buf, 64));
}

TEST(a_frame_the_bus_cannot_carry_is_refused_not_altered) {
    uint8_t data[64] = {0};
    TEST_ASSERT_EQUAL_INT(ESP_OK, can1_bus_ops.open(&fd_2m));
    static const uint8_t bad[] = {9, 11, 13, 25, 33, 63};
    for (size_t i = 0; i < sizeof(bad); i++) {
        bus_msg_t msg = message(1, data, bad[i], BUS_FD_FRAME);
        TEST_ASSERT(can1_bus_ops.send(&msg, 0) != 0);
    }
    bus_msg_t remote = message(1 | CAN_RTR_FLAG, data, 8, BUS_FD_FRAME);
    TEST_ASSERT(can1_bus_ops.send(&remote, 0) != 0);

    /* FD on a port opened classic, and on CAN0 whatever it was opened as. */
    bus_msg_t fd = message(1, data, 8, BUS_FD_FRAME);
    TEST_ASSERT_EQUAL_INT(ESP_OK, can1_bus_ops.close());
    TEST_ASSERT_EQUAL_INT(ESP_OK, can1_bus_ops.open(&classic));
    TEST_ASSERT(can1_bus_ops.send(&fd, 0) != 0);
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&classic));
    TEST_ASSERT(can_bus_ops.send(&fd, 0) != 0);
    TEST_ASSERT_EQUAL_INT(0, nodes[0].nheld + nodes[1].nheld);
}

TEST(fd_is_refused_on_can0_and_at_rates_not_set_up) {
    const bus_cfg_t odd = {.bitrate = 500000, .data_bitrate = 3000000};
    TEST_ASSERT_EQUAL_INT(ESP_ERR_NOT_SUPPORTED, can_bus_ops.open(&fd_2m));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, can1_bus_ops.open(&odd));
    TEST_ASSERT_EQUAL_INT(0, nodes[0].created + nodes[1].created);
}

TEST(the_caller_chooses_how_long_a_full_bus_may_hold_it) {
    uint8_t byte = 0;
    bus_msg_t msg = message(0x123, &byte, 1, 0);
    TEST_ASSERT_EQUAL_INT(ESP_OK, can1_bus_ops.open(&classic));
    nodes[1].full = true;
    TEST_ASSERT(can1_bus_ops.send(&msg, BUS_TX_NO_WAIT) != 0);
    TEST_ASSERT_EQUAL_INT(0, nodes[1].last_wait_ms);
    TEST_ASSERT(can1_bus_ops.send(&msg, BUS_TX_WAIT_SHORT) != 0);
    TEST_ASSERT_EQUAL_INT(10, nodes[1].last_wait_ms);
    TEST_ASSERT(can1_bus_ops.send(&msg, 0) != 0);
    TEST_ASSERT_EQUAL_INT(1000, nodes[1].last_wait_ms);
}

TEST(can1_listens_only_when_asked_to) {
    const bus_cfg_t cfg = {.bitrate = 500000, .listen_only = true};
    TEST_ASSERT_EQUAL_INT(ESP_OK, can1_bus_ops.open(&cfg));
    TEST_ASSERT_TRUE(can1_cfg.flags.enable_listen_only);
    uint8_t byte = 0;
    bus_msg_t msg = message(0x123, &byte, 1, 0);
    TEST_ASSERT_EQUAL_INT(BUS_ERR_TX_FAILED, can1_bus_ops.send(&msg, 0));
    TEST_ASSERT_EQUAL_INT(0, nodes[1].nheld);
}

TEST(a_train_filling_the_chip_fifo_reuses_no_frame_in_flight) {
    TEST_ASSERT_EQUAL_INT(ESP_OK, can1_bus_ops.open(&classic));
    uint8_t byte[BUS_TX_TRAIN_MAX];
    bus_msg_t msgs[BUS_TX_TRAIN_MAX];
    for (unsigned i = 0; i < BUS_TX_TRAIN_MAX; i++)
        msgs[i] = message(0x100 + i, &byte[i], 1, 0);
    memset(byte, 0, sizeof(byte));
    bus_tx_train_t train;
    TEST_ASSERT_EQUAL_INT(
        0, can1_bus_ops.send_train(msgs, BUS_TX_TRAIN_MAX, NULL, &train));
    TEST_ASSERT_EQUAL_INT(CAPACITY, nodes[1].most_held);
    TEST_ASSERT_EQUAL_INT(BUS_TX_TRAIN_MAX, train.sent);

    /* The outcome of each frame lands on its own place in the train. */
    nodes[1].completed = 0;
    nodes[1].fail_frame = 20;
    TEST_ASSERT_EQUAL_INT(
        BUS_ERR_TX_FAILED,
        can1_bus_ops.send_train(msgs, BUS_TX_TRAIN_MAX, NULL, &train));
    TEST_ASSERT_EQUAL_INT(20, train.sent);
}

TEST(quiet_silences_both_ports_and_leaves_nothing_open) {
    can_bus_quiet();
    TEST_ASSERT_EQUAL_INT(1, can0_tx_level);
    TEST_ASSERT_EQUAL_INT(GPIO_MODE_OUTPUT, fake_gpio_direction(PIN_CAN0_TX));
    TEST_ASSERT_EQUAL_INT(1, nodes[1].created);
    TEST_ASSERT_EQUAL_INT(1, nodes[1].deletes);
    TEST_ASSERT_FALSE(nodes[1].live);
    can1_result = ESP_ERR_NOT_FOUND; /* no chip: not fatal */
    can_bus_quiet();
    TEST_ASSERT_EQUAL_INT(1, nodes[1].deletes);
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&classic));
}

TEST(a_missing_can1_controller_costs_only_can1) {
    can1_result = ESP_ERR_NOT_FOUND;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_NOT_FOUND, can1_bus_ops.open(&classic));
    TEST_ASSERT_EQUAL_INT(0, driver_live_objects);
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&classic));
}
