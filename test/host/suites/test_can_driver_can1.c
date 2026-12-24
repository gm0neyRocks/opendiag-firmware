/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * The CAN driver on a board whose CAN1 has a controller of its own, an
 * MCP251xFD (test/host/fixtures/board_can1_mcp251xfd). "aux" is then a full
 * port rather than a listen-only tap, and CAN0 must stay off its bus while
 * CAN1 is the port in use.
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

static int onchip_nodes, can1_nodes, deletes, spi_inits;
static esp_err_t can1_result;
static bool node_live, node_enabled;
static twai_mcp251xfd_node_config_t can1_cfg;
static twai_event_callbacks_t callbacks;
static int node_token;
#define NODE ((twai_node_handle_t) & node_token)
static int can0_tx_level;

/* Frames the driver holds: its queue plus the chip's FIFO. */
#define CAPACITY (4 + TWAI_MCP251XFD_TX_FIFO_DEPTH)
static const twai_frame_t *held[CAPACITY];
static int nheld, completed, fail_frame, most_held;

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
    TEST_ASSERT_FALSE(node_live);
    onchip_nodes++;
    node_live = true;
    *node = NODE;
    return ESP_OK;
}
esp_err_t twai_new_node_mcp251xfd(spi_host_device_t bus,
                                  const twai_mcp251xfd_node_config_t *cfg,
                                  twai_node_handle_t *node) {
    TEST_ASSERT_FALSE(node_live);
    TEST_ASSERT_EQUAL_INT(1, spi_inits);
    if (can1_result)
        return can1_result;
    can1_cfg = *cfg;
    can1_nodes++;
    node_live = true;
    *node = NODE;
    return ESP_OK;
}
esp_err_t twai_node_register_event_callbacks(twai_node_handle_t node,
                                             const twai_event_callbacks_t *cb,
                                             void *arg) {
    callbacks = *cb;
    return ESP_OK;
}
esp_err_t twai_node_enable(twai_node_handle_t node) {
    node_enabled = true;
    return ESP_OK;
}
esp_err_t twai_node_disable(twai_node_handle_t node) {
    node_enabled = false;
    return ESP_OK;
}
esp_err_t twai_node_delete(twai_node_handle_t node) {
    TEST_ASSERT_TRUE(node_live);
    TEST_ASSERT_FALSE(node_enabled);
    node_live = false;
    deletes++;
    return ESP_OK;
}
esp_err_t twai_node_recover(twai_node_handle_t node) { return ESP_OK; }
static void complete_oldest(void) {
    twai_tx_done_event_data_t e = {.is_tx_success = completed != fail_frame,
                                   .done_tx_frame = held[0]};
    completed++;
    memmove(held, held + 1, --nheld * sizeof(held[0]));
    callbacks.on_tx_done(NODE, &e, NULL);
}
esp_err_t twai_node_transmit(twai_node_handle_t node, const twai_frame_t *frame,
                             int ms) {
    TEST_ASSERT_TRUE(node_enabled);
    if (nheld == CAPACITY)
        complete_oldest();
    for (int i = 0; i < nheld; i++)
        TEST_ASSERT(held[i] != frame); /* reused while still in flight */
    held[nheld++] = frame;
    if (nheld > most_held)
        most_held = nheld;
    return ESP_OK;
}
esp_err_t twai_node_transmit_wait_all_done(twai_node_handle_t node, int ms) {
    while (nheld)
        complete_oldest();
    return ESP_OK;
}
esp_err_t twai_node_receive_from_isr(twai_node_handle_t node,
                                     twai_frame_t *frame) {
    return ESP_FAIL;
}
esp_err_t twai_node_get_info(twai_node_handle_t node,
                             twai_node_status_t *status,
                             twai_node_record_t *record) {
    if (status) {
        memset(status, 0, sizeof(*status));
        status->state = node_enabled ? TWAI_ERROR_ACTIVE : TWAI_ERROR_BUS_OFF;
    }
    if (record)
        memset(record, 0, sizeof(*record));
    return ESP_OK;
}

void td_setup(void) {
    driver_rtos_reset();
    fake_gpio_reset();
    memset(&callbacks, 0, sizeof(callbacks));
    TEST_ASSERT_FALSE(node_live);
    onchip_nodes = can1_nodes = deletes = 0;
    nheld = completed = most_held = 0;
    fail_frame = -1;
    can1_result = ESP_OK;
    can0_tx_level = -1;
    driver_exit_on_wait = true;
}
void td_teardown(void) {
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_teardown());
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_use_aux(false));
    TEST_ASSERT_FALSE(node_live);
}

static bool can0_held_recessive(void) {
    return can0_tx_level == 1 &&
           fake_gpio_direction(PIN_CAN0_TX) == GPIO_MODE_OUTPUT;
}

TEST(can0_is_the_default_port) {
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_setup(500000));
    TEST_ASSERT_EQUAL_INT(1, onchip_nodes);
    TEST_ASSERT_EQUAL_INT(0, can1_nodes);
    TEST_ASSERT_FALSE(can_bus_aux());
}

TEST(aux_opens_can1_as_a_full_port_and_keeps_can0_quiet) {
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_use_aux(true));
    TEST_ASSERT_TRUE(can_bus_aux());
    const bus_cfg_t cfg = {.bitrate = 250000};
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&cfg));
    TEST_ASSERT_EQUAL_INT(0, onchip_nodes);
    TEST_ASSERT_EQUAL_INT(1, can1_nodes);
    TEST_ASSERT_EQUAL_INT(250000, can1_cfg.bit_timing.bitrate);
    TEST_ASSERT_EQUAL_INT(PIN_CAN1_CS, can1_cfg.io_cfg.cs_gpio);
    TEST_ASSERT_EQUAL_INT(PIN_CAN1_INT, can1_cfg.io_cfg.int_gpio);
    TEST_ASSERT_FALSE(can1_cfg.flags.enable_listen_only);
    TEST_ASSERT_TRUE(can0_held_recessive());
    uint8_t byte = 0;
    bus_msg_t msg = {.data = &byte, .len = 1, .id = 0x123};
    TEST_ASSERT_EQUAL_INT(0, can_bus_ops.send(&msg, BUS_TX_WAIT_DONE));
    TEST_ASSERT_EQUAL_INT(1, completed);
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_STATE, can_bus_use_aux(false));
}

TEST(can1_listens_only_when_asked_to) {
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_use_aux(true));
    const bus_cfg_t cfg = {.bitrate = 500000, .listen_only = true};
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&cfg));
    TEST_ASSERT_TRUE(can1_cfg.flags.enable_listen_only);
    uint8_t byte = 0;
    bus_msg_t msg = {.data = &byte, .len = 1, .id = 0x123};
    TEST_ASSERT_EQUAL_INT(BUS_ERR_TX_FAILED, can_bus_ops.send(&msg, 0));
    TEST_ASSERT_EQUAL_INT(0, nheld);
}

TEST(a_train_filling_the_chip_fifo_reuses_no_frame_in_flight) {
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_use_aux(true));
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_setup(500000));
    uint8_t byte[BUS_TX_TRAIN_MAX];
    bus_msg_t msgs[BUS_TX_TRAIN_MAX];
    memset(msgs, 0, sizeof(msgs));
    for (unsigned i = 0; i < BUS_TX_TRAIN_MAX; i++) {
        msgs[i].data = &byte[i];
        msgs[i].len = 1;
        msgs[i].id = 0x100 + i;
    }
    bus_tx_train_t train;
    TEST_ASSERT_EQUAL_INT(
        0, can_bus_ops.send_train(msgs, BUS_TX_TRAIN_MAX, NULL, &train));
    TEST_ASSERT_EQUAL_INT(CAPACITY, most_held);
    TEST_ASSERT_EQUAL_INT(BUS_TX_TRAIN_MAX, train.sent);

    /* The outcome of each frame lands on its own place in the train. */
    completed = 0;
    fail_frame = 20;
    TEST_ASSERT_EQUAL_INT(
        BUS_ERR_TX_FAILED,
        can_bus_ops.send_train(msgs, BUS_TX_TRAIN_MAX, NULL, &train));
    TEST_ASSERT_EQUAL_INT(20, train.sent);
}

TEST(quiet_resets_the_can1_controller_and_leaves_nothing_open) {
    can_bus_quiet();
    TEST_ASSERT_EQUAL_INT(1, can1_nodes);
    TEST_ASSERT_EQUAL_INT(1, deletes);
    TEST_ASSERT_FALSE(node_live);
    can1_result = ESP_ERR_NOT_FOUND; /* no chip: not fatal */
    can_bus_quiet();
    TEST_ASSERT_EQUAL_INT(1, deletes);
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_setup(500000));
}

TEST(a_missing_can1_controller_fails_the_open_cleanly) {
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_use_aux(true));
    can1_result = ESP_ERR_NOT_FOUND;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_NOT_FOUND, can_bus_setup(500000));
    TEST_ASSERT_EQUAL_INT(0, driver_live_objects);
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_use_aux(false));
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_setup(500000));
}
