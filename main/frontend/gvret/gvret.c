/* SPDX-License-Identifier: GPL-3.0-only */
#include "gvret.h"
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "board_features.h"
#include "can_frame.h"
#include "can_rate.h"
#include "comm_iface.h"
#include "vif.h"

#define TAG "GVRET"

#define GVRET_START 0xF1
/* Reported by GET_DEVICE_INFO. SavvyCAN only displays it. */
#define GVRET_BUILD_NUM 618

#if OPENDIAG_HAS_CAN1_MCP251XFD
#define GVRET_BUSES 2
#else
#define GVRET_BUSES 1
#endif

/** Frames forwarded per bus and poll(), so that neither bus starves the other
 *  and input still gets a look in. */
#define GVRET_RX_BURST 32

/** One transport write's worth; see SLCAN_TX_BUF. */
#define GVRET_TX_BUF 512

/** Longest record out: F1, type, time, id, length, bus, 64 bytes, checksum. */
#define GVRET_RECORD_MAX (2 + 4 + 4 + 1 + 1 + 64 + 1)

typedef enum {
    CMD_BUILD_CAN_FRAME = 0,
    CMD_TIME_SYNC = 1,
    CMD_DIG_INPUTS = 2,
    CMD_ANA_INPUTS = 3,
    CMD_SET_DIG_OUT = 4,
    CMD_SETUP_CANBUS = 5,
    CMD_GET_CANBUS_PARAMS = 6,
    CMD_GET_DEVICE_INFO = 7,
    CMD_SET_SW_MODE = 8,
    CMD_KEEPALIVE = 9,
    CMD_SET_SYSTYPE = 10,
    CMD_ECHO_CAN_FRAME = 11,
    CMD_GET_NUM_BUSES = 12,
    CMD_GET_EXT_BUSES = 13,
    CMD_SET_EXT_BUSES = 14,
    CMD_BUILD_FD_FRAME = 20,
    CMD_SETUP_FD = 21,
    CMD_GET_FD = 22,
} gvret_cmd_t;

typedef struct {
    bool enabled;
    bool listen_only;
    uint32_t bitrate;
    uint32_t data_bitrate;
    /* The last send found the bus's queue still full: do not wait on it again
     * until it moves, or a dead bus holds up the live one. */
    bool stalled;
    uint32_t tx_dropped;
    bool overrun_logged;
} gvret_bus_t;

static struct {
    enum { IDLE, COMMAND, BODY } state;
    uint8_t cmd;
    uint8_t body[6 + 64 + 1];
    size_t have, need;

    gvret_bus_t bus[GVRET_BUSES];

    /* Input was lost on the way here (BLE; USB makes its host wait). What
     * follows a hole can read as a frame nobody sent, so nothing is taken until
     * the client pauses and a command can be trusted to start one. */
    uint32_t rx_dropped;
    bool lossy;
    int64_t last_input_us;

    uint8_t txbuf[GVRET_TX_BUF];
    size_t txlen;
} g;

/* Outlives a session, unlike the rest: set from the shell. */
static volatile uint32_t data_rate = 2000000;

static const vif_bus_t bus_ids[] = {VIF_BUS_CAN0, VIF_BUS_CAN1};

/* ------------------------------------------------------------------ *
 * Output
 * ------------------------------------------------------------------ */

static void flush(void) {
    if (g.txlen) {
        vif_link_write(g.txbuf, g.txlen);
        g.txlen = 0;
    }
    vif_link_flush();
}

static void put(const uint8_t *data, size_t len) {
    if (len > sizeof(g.txbuf) - g.txlen)
        flush();
    memcpy(&g.txbuf[g.txlen], data, len);
    g.txlen += len;
}

static size_t put_le32(uint8_t *p, uint32_t v) {
    for (int i = 0; i < 4; i++)
        p[i] = (uint8_t)(v >> (8 * i));
    return 4;
}

static uint32_t get_le32(const uint8_t *p) {
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
           (uint32_t)p[3] << 24;
}

static void put_frame(unsigned bus, const bus_msg_t *msg) {
    uint8_t rec[GVRET_RECORD_MAX];
    size_t n = 0;
    /* The protocol has no remote frames; one is shown as an empty frame. A
     * classic length code above 8 still means eight bytes. */
    uint8_t len = (msg->id & CAN_RTR_FLAG)                      ? 0
                  : (!(msg->fd & BUS_FD_FRAME) && msg->len > 8) ? 8
                                                                : msg->len;

    rec[n++] = GVRET_START;
    rec[n++] =
        (msg->fd & BUS_FD_FRAME) ? CMD_BUILD_FD_FRAME : CMD_BUILD_CAN_FRAME;
    n += put_le32(&rec[n], msg->timestamp_us);
    n += put_le32(&rec[n], (msg->id & CAN_EFF_FLAG)
                               ? (msg->id & CAN_EFF_MASK) | 0x80000000u
                               : msg->id & CAN_SFF_MASK);
    if (msg->fd & BUS_FD_FRAME) {
        /* Bit 7, as in the frames a client sends: bit rate switch. */
        rec[n++] = (uint8_t)(len | ((msg->fd & BUS_FD_BRS) ? 0x80 : 0));
        rec[n++] = (uint8_t)bus;
    } else {
        rec[n++] = (uint8_t)(len | bus << 4);
    }
    memcpy(&rec[n], msg->data, len);
    n += len;
    rec[n++] = 0; /* checksum: no client checks it */
    put(rec, n);
}

/* ------------------------------------------------------------------ *
 * Buses
 * ------------------------------------------------------------------ */

static bool bus_is_open(unsigned i) {
    return vif_bus_is_open(VIF_OWNER_LINK, bus_ids[i]);
}

/* Bring bus @p i to what its settings ask for. */
static void bus_apply(unsigned i) {
    gvret_bus_t *b = &g.bus[i];

    b->stalled = false;
    b->overrun_logged = false;
    if (!b->enabled) {
        vif_bus_close(VIF_OWNER_LINK, bus_ids[i]);
        return;
    }
    const vif_bus_cfg_t cfg = {
        .bitrate = b->bitrate,
        .listen_only = b->listen_only,
        /* The data phase is never slower than the arbitration phase. */
        .data_bitrate = b->data_bitrate,
    };
    esp_err_t err = vif_bus_open(VIF_OWNER_LINK, bus_ids[i], &cfg);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "bus %u did not open: %s", i, esp_err_to_name(err));
}

static void setup_canbus(unsigned i, uint32_t v) {
    if (i >= GVRET_BUSES)
        return;
    gvret_bus_t want = g.bus[i];
    want.enabled = v != 0;
    if (v) {
        want.bitrate = v & 0xFFFFF;
        /* Bit 31: the client also says whether the bus is on and may talk. */
        if (v & 0x80000000u) {
            want.enabled = (v & 0x40000000u) != 0;
            want.listen_only = (v & 0x20000000u) != 0;
        }
    }
    if (want.enabled && !can_rate_supported(want.bitrate)) {
        ESP_LOGE(TAG, "bus %u: %lu bit/s is not supported", i,
                 (unsigned long)want.bitrate);
        want.enabled = false;
        want.bitrate = g.bus[i].bitrate;
    }
    /* SavvyCAN sends both buses whenever either changes: leave one that is
     * already as asked alone, so its traffic is not interrupted. */
    bool same = want.enabled == g.bus[i].enabled &&
                want.bitrate == g.bus[i].bitrate &&
                want.listen_only == g.bus[i].listen_only &&
                want.enabled == bus_is_open(i);
    g.bus[i] = want;
    if (!same)
        bus_apply(i);
}

static void setup_fd(unsigned i, bool on, uint32_t rate) {
    if (i != 1 || i >= GVRET_BUSES)
        return; /* only CAN1 carries FD */
    if (!can_data_rate_supported(rate))
        rate = g.bus[i].data_bitrate ? g.bus[i].data_bitrate : data_rate;
    if (!on)
        rate = 0;
    if (rate == g.bus[i].data_bitrate)
        return;
    g.bus[i].data_bitrate = rate;
    if (g.bus[i].enabled)
        bus_apply(i);
}

static void send_frame(unsigned i, bool fd, uint8_t *body) {
    uint32_t id = get_le32(body);
    uint8_t len = body[5];
    bus_msg_t msg;

    if (i >= GVRET_BUSES || !bus_is_open(i))
        return;
    gvret_bus_t *b = &g.bus[i];
    id = (id & 0x80000000u) ? (id & CAN_EFF_MASK) | CAN_EFF_FLAG
                            : id & CAN_SFF_MASK;
    bus_msg_tx(&msg, &body[6], fd ? len & 0x7F : len, id);
    if (fd)
        msg.fd = BUS_FD_FRAME | ((len & 0x80) ? BUS_FD_BRS : 0);
    int rc = vif_bus_send(VIF_OWNER_LINK, bus_ids[i], &msg,
                          b->stalled ? BUS_TX_NO_WAIT : BUS_TX_WAIT_SHORT);
    if (rc != 0 && b->tx_dropped++ == 0)
        ESP_LOGW(TAG, "bus %u is not taking frames; dropping them", i);
    b->stalled = rc != 0;
}

/* ------------------------------------------------------------------ *
 * Commands
 * ------------------------------------------------------------------ */

/* Bytes that follow the command, or 0 for one that is complete as it is. The
 * frame commands grow once their length byte is in. */
static size_t body_len(uint8_t cmd) {
    switch (cmd) {
    case CMD_BUILD_CAN_FRAME:
    case CMD_ECHO_CAN_FRAME:
    case CMD_BUILD_FD_FRAME:
        return 6;
    case CMD_SETUP_CANBUS:
        return 8;
    case CMD_SET_EXT_BUSES:
        return 12;
    case CMD_SETUP_FD:
        return 6;
    case CMD_SET_DIG_OUT:
    case CMD_SET_SW_MODE:
    case CMD_SET_SYSTYPE:
        return 1;
    default:
        return 0;
    }
}

static void answer(uint8_t cmd) {
    uint8_t r[32] = {GVRET_START, cmd};
    size_t n = 2;

    switch (cmd) {
    case CMD_TIME_SYNC:
        n += put_le32(&r[n], (uint32_t)esp_timer_get_time());
        break;
    case CMD_DIG_INPUTS: /* none; state and checksum */
        n += 2;
        break;
    case CMD_ANA_INPUTS: /* none; seven readings and checksum */
        n += 15;
        break;
    case CMD_GET_CANBUS_PARAMS:
        for (unsigned i = 0; i < 2; i++) {
            if (i < GVRET_BUSES) {
                r[n++] = (uint8_t)((bus_is_open(i) ? 1 : 0) |
                                   (g.bus[i].listen_only ? 0x10 : 0));
                n += put_le32(&r[n], g.bus[i].bitrate);
            } else {
                n += 5;
            }
        }
        break;
    case CMD_GET_DEVICE_INFO: /* build, EEPROM version, file type, autolog,
                                 single wire */
        r[n++] = GVRET_BUILD_NUM & 0xFF;
        r[n++] = GVRET_BUILD_NUM >> 8;
        r[n++] = 0x20;
        n += 3;
        break;
    case CMD_KEEPALIVE:
        r[n++] = 0xDE;
        r[n++] = 0xAD;
        break;
    case CMD_GET_NUM_BUSES:
        r[n++] = GVRET_BUSES;
        break;
    case CMD_GET_EXT_BUSES: /* no single wire CAN or LIN */
        n += 15;
        break;
    case CMD_GET_FD: /* per bus: bit 0 capable, bit 1 on; data rate */
        r[n++] = GVRET_BUSES;
        for (unsigned i = 0; i < GVRET_BUSES; i++) {
            r[n++] =
                (uint8_t)((i == 1 ? 1 : 0) | (g.bus[i].data_bitrate ? 2 : 0));
            n += put_le32(&r[n], g.bus[i].data_bitrate);
        }
        break;
    default:
        return; /* unknown: say nothing, as other GVRET devices do */
    }
    put(r, n);
}

static void execute(void) {
    uint8_t *b = g.body;

    switch (g.cmd) {
    case CMD_BUILD_CAN_FRAME:
        send_frame(b[4], false, b);
        break;
    case CMD_BUILD_FD_FRAME:
        send_frame(b[4], true, b);
        break;
    case CMD_ECHO_CAN_FRAME: {
        uint32_t id = get_le32(b);
        bus_msg_t msg;
        bus_msg_tx(&msg, &b[6], b[5],
                   (id & 0x80000000u) ? (id & CAN_EFF_MASK) | CAN_EFF_FLAG
                                      : id & CAN_SFF_MASK);
        msg.timestamp_us = (uint32_t)esp_timer_get_time();
        put_frame(0, &msg);
        break;
    }
    case CMD_SETUP_CANBUS:
        setup_canbus(0, get_le32(&b[0]));
        setup_canbus(1, get_le32(&b[4]));
        break;
    case CMD_SETUP_FD:
        setup_fd(b[0], (b[1] & 2) != 0, get_le32(&b[2]));
        break;
    default:
        break; /* outputs, single wire, board type: not on this hardware */
    }
}

static void feed_byte(uint8_t c) {
    switch (g.state) {
    case IDLE:
        /* 0xE7 asks for the binary mode, which is the only one here. */
        if (c == GVRET_START)
            g.state = COMMAND;
        break;
    case COMMAND:
        g.cmd = c;
        g.have = 0;
        g.need = body_len(c);
        if (g.need) {
            g.state = BODY;
        } else {
            g.state = IDLE;
            answer(c);
        }
        break;
    case BODY:
        g.body[g.have++] = c;
        if (g.have == 6 && g.need == 6 &&
            (g.cmd == CMD_BUILD_CAN_FRAME || g.cmd == CMD_ECHO_CAN_FRAME ||
             g.cmd == CMD_BUILD_FD_FRAME)) {
            /* The length is in: data and a checksum follow. */
            uint8_t len = g.cmd == CMD_BUILD_FD_FRAME ? c & 0x7F : c & 0x0F;
            if (len > (g.cmd == CMD_BUILD_FD_FRAME ? 64 : 8)) {
                g.state = IDLE; /* not a length: wait for the next command */
                break;
            }
            if (g.cmd != CMD_BUILD_FD_FRAME)
                g.body[5] = len;
            g.need += len + 1u;
            break;
        }
        if (g.have == g.need) {
            g.state = IDLE;
            execute();
        }
        break;
    }
}

/* ------------------------------------------------------------------ *
 * Front-end
 * ------------------------------------------------------------------ */

/* Quiet needed after a loss: longer than the gaps inside one message. */
#define GVRET_RESYNC_US 100000

static bool input_lost(void) {
    uint32_t dropped = comm_port_rx_dropped(vif_link_port());
    if (dropped != g.rx_dropped) {
        g.rx_dropped = dropped;
        g.state = IDLE;
        if (!g.lossy)
            ESP_LOGW(TAG, "input lost: ignoring it until the client pauses");
        g.lossy = true;
        g.last_input_us = esp_timer_get_time();
    }
    return g.lossy;
}

static bool gvret_fe_start(void) {
    memset(&g, 0, sizeof(g));
    g.rx_dropped = comm_port_rx_dropped(vif_link_port());
    for (unsigned i = 0; i < GVRET_BUSES; i++) {
        g.bus[i].enabled = true;
        g.bus[i].bitrate = 500000;
        g.bus[i].data_bitrate = i == 1 ? data_rate : 0;
        /* A bus that will not open, say because the shell holds it, does not
         * cost the client the other one. */
        bus_apply(i);
    }
    return true;
}

static void gvret_fe_feed(const uint8_t *data, size_t len) {
    g.last_input_us = esp_timer_get_time();
    if (input_lost())
        return;
    for (size_t i = 0; i < len; i++)
        feed_byte(data[i]);
    if (g.txlen)
        flush();
}

static void gvret_fe_poll(void) {
    uint8_t data[64];

    if (input_lost() && !comm_port_rx_pending(vif_link_port()) &&
        esp_timer_get_time() - g.last_input_us > GVRET_RESYNC_US)
        g.lossy = false;

    for (unsigned i = 0; i < GVRET_BUSES; i++) {
        if (!bus_is_open(i))
            continue;
        for (int n = 0; n < GVRET_RX_BURST; n++) {
            bus_msg_t msg;
            bus_msg_init(&msg, data, sizeof(data));
            if (vif_bus_recv(VIF_OWNER_LINK, bus_ids[i], &msg, 0) < 0)
                break;
            if ((msg.status & BUS_RX_BUFFER_OVERFLOW) &&
                !g.bus[i].overrun_logged) {
                /* The protocol cannot tell the client. */
                g.bus[i].overrun_logged = true;
                ESP_LOGW(TAG, "bus %u: frames lost, receive queue full", i);
            }
            /* A loss with nothing after it, or bus-off, carries no frame. */
            if (msg.status & BUS_RX_LINK_DOWN ||
                ((msg.status & BUS_RX_BUFFER_OVERFLOW) && !msg.id && !msg.len))
                continue;
            put_frame(i, &msg);
        }
    }
    if (g.txlen)
        flush();
}

static void gvret_fe_stop(void) { flush(); }

static const vif_frontend_t gvret_frontend = {
    .name = "gvret",
    .start = gvret_fe_start,
    .feed = gvret_fe_feed,
    .poll = gvret_fe_poll,
    .stop = gvret_fe_stop,
};

bool gvret_set_data_rate(uint32_t rate) {
    if (rate && !can_data_rate_supported(rate))
        return false;
    data_rate = rate;
    return true;
}

uint32_t gvret_data_rate(void) { return data_rate; }

void gvret_register(void) {
    if (vif_frontend_register(&gvret_frontend) != ESP_OK)
        ESP_LOGE(TAG, "failed to register the GVRET front-end");
}
