/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * The CAN driver on a board whose transceiver has no silent input
 * (test/host/fixtures/board_no_silent). The controller alone cannot be trusted
 * to stay off the bus in listen-only mode on this chip, so can_bus.c must give
 * a listen-only node no TX pin and hold the pad recessive itself. These tests
 * check who owns the TX pad, and at what level, at each step.
 */
#include <string.h>
#include "esp_twai_onchip.h"
#include "bus_tx.h"
#include "can_bus.h"
#include "driver/gpio.h"
#include "driver_rtos.h"
#include "fake_gpio.h"
#include "pinout.h"
#include "td_test.h"

#ifdef PIN_CAN0_SILENT
#error "this suite must build against the no-silent fixture board"
#endif

enum operation { NEW, ENABLE, DISABLE, DELETE, TRANSMIT, OP_COUNT };
static esp_err_t result[OP_COUNT];
static int calls[OP_COUNT];
static bool node_live, node_enabled;
static twai_onchip_node_config_t last_cfg;
static twai_event_callbacks_t callbacks;
static void *callback_ctx;
static int node_token;
#define NODE ((twai_node_handle_t) & node_token)

/* The TX pad: driven by the controller while a node holds it as its TX pin,
 * otherwise a plain GPIO at tx_level (-1 when nothing has set it). */
static bool pad_on_controller;
static int tx_level;

esp_err_t gpio_set_level(gpio_num_t pin, uint32_t value) {
    if (pin == PIN_CAN0_TX)
        tx_level = (int)value;
    return ESP_OK;
}

/* A plain GPIO output held high, and not on the controller. */
static bool pad_held_recessive(void) {
    return !pad_on_controller && tx_level == 1 &&
           fake_gpio_direction(PIN_CAN0_TX) == GPIO_MODE_OUTPUT;
}

esp_err_t twai_new_node_onchip(const twai_onchip_node_config_t *cfg,
                               twai_node_handle_t *node) {
    calls[NEW]++;
    if (result[NEW])
        return result[NEW];
    last_cfg = *cfg;
    TEST_ASSERT_FALSE(node_live);
    /* What the real driver does: a node with a TX pin routes the controller
     * to it, one without leaves the pad alone. It refuses no TX pin unless
     * the node is listen-only. */
    if (cfg->io_cfg.tx == GPIO_NUM_NC)
        TEST_ASSERT_TRUE(cfg->flags.enable_listen_only);
    else
        pad_on_controller = true;
    node_live = true;
    *node = NODE;
    return ESP_OK;
}
esp_err_t twai_node_register_event_callbacks(twai_node_handle_t node,
                                             const twai_event_callbacks_t *cb,
                                             void *arg) {
    callbacks = *cb;
    callback_ctx = arg;
    return ESP_OK;
}
esp_err_t twai_node_enable(twai_node_handle_t node) {
    calls[ENABLE]++;
    node_enabled = true;
    return ESP_OK;
}
esp_err_t twai_node_disable(twai_node_handle_t node) {
    calls[DISABLE]++;
    if (result[DISABLE])
        return result[DISABLE];
    node_enabled = false;
    return ESP_OK;
}
esp_err_t twai_node_delete(twai_node_handle_t node) {
    calls[DELETE]++;
    if (result[DELETE])
        return result[DELETE];
    TEST_ASSERT_FALSE(node_enabled);
    node_live = false;
    /* The driver releases the pad in some state of its own. */
    pad_on_controller = false;
    tx_level = -1;
    fake_gpio_reset();
    return ESP_OK;
}
esp_err_t twai_node_recover(twai_node_handle_t node) { return ESP_OK; }
esp_err_t twai_node_transmit(twai_node_handle_t node, const twai_frame_t *frame,
                             int ms) {
    calls[TRANSMIT]++;
    return ESP_OK;
}
esp_err_t twai_node_transmit_wait_all_done(twai_node_handle_t node, int ms) {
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
    memset(result, 0, sizeof(result));
    memset(calls, 0, sizeof(calls));
    memset(&callbacks, 0, sizeof(callbacks));
    TEST_ASSERT_FALSE(node_live);
    pad_on_controller = false;
    tx_level = -1;
    driver_exit_on_wait = true;
}
void td_teardown(void) {
    memset(result, 0, sizeof(result));
    driver_exit_on_wait = true;
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_teardown());
    TEST_ASSERT_FALSE(node_live);
}

TEST(listen_only_node_has_no_tx_pin_and_the_pad_is_held_recessive) {
    const bus_cfg_t cfg = {.bitrate = 250000, .listen_only = true};
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&cfg));
    TEST_ASSERT_TRUE(last_cfg.flags.enable_listen_only);
    TEST_ASSERT_EQUAL_INT(GPIO_NUM_NC, last_cfg.io_cfg.tx);
    TEST_ASSERT_EQUAL_INT(PIN_CAN0_RX, last_cfg.io_cfg.rx);
    TEST_ASSERT_TRUE(pad_held_recessive());

    uint8_t byte = 0;
    bus_msg_t msg = {.data = &byte, .len = 1, .id = 0x7DF};
    TEST_ASSERT_EQUAL_INT(BUS_ERR_TX_FAILED, can_bus_ops.send(&msg, 0));
    TEST_ASSERT_EQUAL_INT(0, calls[TRANSMIT]);
}

TEST(normal_node_gets_the_tx_pin) {
    const bus_cfg_t cfg = {.bitrate = 500000};
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&cfg));
    TEST_ASSERT_FALSE(last_cfg.flags.enable_listen_only);
    TEST_ASSERT_EQUAL_INT(PIN_CAN0_TX, last_cfg.io_cfg.tx);
    TEST_ASSERT_TRUE(pad_on_controller);
}

TEST(closing_a_normal_node_hands_the_pad_back_recessive) {
    const bus_cfg_t cfg = {.bitrate = 500000};
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&cfg));
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.close());
    TEST_ASSERT_FALSE(node_live);
    TEST_ASSERT_TRUE(pad_held_recessive());
}

TEST(listen_only_after_a_normal_session_still_has_no_tx_pin) {
    const bus_cfg_t normal = {.bitrate = 500000};
    const bus_cfg_t listen = {.bitrate = 250000, .listen_only = true};
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&normal));
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.close());
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&listen));
    TEST_ASSERT_EQUAL_INT(GPIO_NUM_NC, last_cfg.io_cfg.tx);
    TEST_ASSERT_TRUE(pad_held_recessive());
}

TEST(a_failed_delete_leaves_the_pad_to_the_live_node_until_the_retry) {
    const bus_cfg_t cfg = {.bitrate = 500000};
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_ops.open(&cfg));
    result[DELETE] = ESP_FAIL;
    TEST_ASSERT_EQUAL_INT(ESP_FAIL, can_bus_ops.close());
    TEST_ASSERT_TRUE(node_live);
    /* The node still holds the pad: taking it from under the driver would
     * leave the two disagreeing about who drives it. The controller is
     * disabled, so its output is recessive meanwhile. */
    TEST_ASSERT_TRUE(pad_on_controller);
    TEST_ASSERT_FALSE(node_enabled);

    result[DELETE] = ESP_OK;
    TEST_ASSERT_EQUAL_INT(ESP_OK, can_bus_teardown());
    TEST_ASSERT_TRUE(pad_held_recessive());
}

TEST(a_failed_open_leaves_the_pad_recessive) {
    result[NEW] = ESP_FAIL;
    const bus_cfg_t cfg = {.bitrate = 500000};
    TEST_ASSERT_EQUAL_INT(ESP_FAIL, can_bus_ops.open(&cfg));
    TEST_ASSERT_FALSE(node_live);
    TEST_ASSERT_TRUE(pad_held_recessive());
}
