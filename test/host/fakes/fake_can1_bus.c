/* SPDX-License-Identifier: GPL-3.0-only */
#include "fake_can1_bus.h"
#include <string.h>
#include "bus_tx.h"
#include "can_bus.h"

#define STAGED_MAX 128

fake_can1_t fake_can1;

static struct {
    bus_msg_t msg;
    uint8_t data[64];
} staged[STAGED_MAX];
static int head, count;

void fake_can1_reset(void) {
    memset(&fake_can1, 0, sizeof(fake_can1));
    head = count = 0;
}

void fake_can1_stage(uint32_t id, const uint8_t *data, uint8_t len, uint8_t fd,
                     uint32_t timestamp_us) {
    if (count == STAGED_MAX)
        return;
    int i = (head + count++) % STAGED_MAX;
    staged[i].msg = (bus_msg_t){
        .id = id, .len = len, .fd = fd, .timestamp_us = timestamp_us};
    if (len)
        memcpy(staged[i].data, data, len);
}

static esp_err_t open_port(const bus_cfg_t *cfg) {
    if (fake_can1.fail_open)
        return ESP_ERR_NOT_FOUND;
    fake_can1.cfg = *cfg;
    fake_can1.open = true;
    fake_can1.opens++;
    return ESP_OK;
}

static esp_err_t close_port(void) {
    fake_can1.open = false;
    return ESP_OK;
}

static int send(const bus_msg_t *msg, uint32_t flags) {
    fake_can1.sends++;
    fake_can1.last_flags = flags;
    if (fake_can1.full || fake_can1.cfg.listen_only)
        return BUS_ERR_TX_FAILED;
    fake_can1.last = *msg;
    fake_can1.last.data = fake_can1.last_data;
    memcpy(fake_can1.last_data, msg->data, msg->len);
    return 0;
}

static int recv(bus_msg_t *msg, TickType_t wait) {
    if (!count)
        return BUS_ERR_TIMEOUT;
    const bus_msg_t *in = &staged[head].msg;
    if (msg->cap < in->len)
        return BUS_ERR_NO_SPACE;
    memcpy(msg->data, staged[head].data, in->len);
    msg->id = in->id;
    msg->len = in->len;
    msg->fd = in->fd;
    msg->timestamp_us = in->timestamp_us;
    msg->status = 0;
    head = (head + 1) % STAGED_MAX;
    count--;
    return msg->len;
}

static bus_listener_t listener;

const bus_ops_t can1_bus_ops = {
    .name = "CAN1",
    .open = open_port,
    .close = close_port,
    .send = send,
    .recv = recv,
    .listener = &listener,
};
