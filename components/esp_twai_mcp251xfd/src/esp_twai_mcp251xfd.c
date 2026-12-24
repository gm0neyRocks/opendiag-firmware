/*
 * SPDX-FileCopyrightText: 2026 gm0ney
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * ESP-IDF TWAI node (struct twai_node_base) on an MCP2517FD / MCP2518FD.
 * The node layout follows Espressif's esp_twai_mcp2515 component; the chip
 * work is done by the portable core in mcp251xfd_core.c.
 *
 * Concurrency: the core is owned by one task at a time through a recursive
 * mutex. The INT# GPIO interrupt only wakes the worker task; it never
 * touches SPI. (esp_twai_mcp2515 runs SPI inside its GPIO ISR, which
 * collides with task-context SPI and can leave a falling-edge interrupt
 * line stuck low for good: esp-twai-components issue #11.) The worker
 * services the chip until INT# reads high again before it sleeps, so an
 * edge that arrives mid-service is never lost.
 */

#include "esp_twai_mcp251xfd.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_private/twai_interface.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#include "mcp251xfd_core.h"
#include "mcp251xfd_regs.h"

static const char *TAG = "twai_mcp251xfd";

#define DEFAULT_OSC_HZ 40000000
#define DEFAULT_SPI_HZ 16000000
#define WORKER_STACK 4096
#define SERVICE_PASSES 64
#define STATE_POLL_MS 100

#define EV_IDLE BIT0
#define EV_EXITED BIT1

typedef struct {
    struct twai_node_base api_base;
    mcp_dev_t dev; /* holds the SPI buffers: allocated in internal RAM */

    spi_device_handle_t spi;
    gpio_num_t int_gpio;
    bool isr_added;
    SemaphoreHandle_t lock;
    TaskHandle_t task;
    QueueHandle_t txq;
    EventGroupHandle_t events;

    const twai_frame_t *inflight[MCP_SEQ_MASK + 1];
    twai_event_callbacks_t cbs;
    void *user_data;

    /* Frames accepted by transmit and not yet reported through on_tx_done.
     * EV_IDLE is only a wake-up; this is what says whether we are idle. */
    atomic_uint outstanding;
    atomic_bool enabled;
    atomic_bool stopping;
    bool fd;
    bool listen_only;
    uint8_t mode;

    uint32_t ts_res_hz;
    uint32_t ts_last;
    uint64_t ts_wraps;

    twai_frame_t rx_frame;
    uint8_t rx_data[TWAIFD_FRAME_MAX_LEN];
    bool in_rx_cb;
    bool rx_pending;

    twai_node_record_t record;
    uint32_t devid;
} mcp_ctx_t;

static esp_err_t to_esp(int ret) {
    switch (ret) {
    case MCP_OK:
        return ESP_OK;
    case MCP_EINVAL:
        return ESP_ERR_INVALID_ARG;
    case MCP_ENOSPC:
        return ESP_ERR_NO_MEM;
    case MCP_ETIMEDOUT:
        return ESP_ERR_TIMEOUT;
    case MCP_ENODEV:
        return ESP_ERR_NOT_FOUND;
    default:
        return ESP_FAIL;
    }
}

static inline void lock(mcp_ctx_t *ctx) {
    xSemaphoreTakeRecursive(ctx->lock, portMAX_DELAY);
}
static inline void unlock(mcp_ctx_t *ctx) {
    xSemaphoreGiveRecursive(ctx->lock);
}

static bool in_worker(mcp_ctx_t *ctx) {
    return ctx->task && xTaskGetCurrentTaskHandle() == ctx->task;
}

/* ------------------------------------------------------------------ */
/* Core I/O                                                            */
/* ------------------------------------------------------------------ */

static int spi_xfer(void *user, const uint8_t *tx, uint8_t *rx, size_t len) {
    mcp_ctx_t *ctx = user;
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_polling_transmit(ctx->spi, &t) == ESP_OK ? 0 : -1;
}

static void spi_delay(void *user, uint32_t us) {
    if (us >= 1000 && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        vTaskDelay(pdMS_TO_TICKS((us + 999) / 1000));
    } else {
        esp_rom_delay_us(us);
    }
}

/* ------------------------------------------------------------------ */
/* Core events -> TWAI callbacks (worker task, lock held)              */
/* ------------------------------------------------------------------ */

static twai_error_state_t to_twai_state(mcp_state_t s) {
    switch (s) {
    case MCP_STATE_WARNING:
        return TWAI_ERROR_WARNING;
    case MCP_STATE_PASSIVE:
        return TWAI_ERROR_PASSIVE;
    case MCP_STATE_BUS_OFF:
        return TWAI_ERROR_BUS_OFF;
    default:
        return TWAI_ERROR_ACTIVE;
    }
}

static uint64_t rx_timestamp(mcp_ctx_t *ctx, uint32_t us) {
    if (!ctx->ts_res_hz) {
        return 0;
    }
    if (us < ctx->ts_last) {
        ctx->ts_wraps++;
    }
    ctx->ts_last = us;
    uint64_t full = (ctx->ts_wraps << 32) | us;
    return full * ctx->ts_res_hz / 1000000u;
}

static void ev_rx(void *arg, const mcp_frame_t *f) {
    mcp_ctx_t *ctx = arg;
    twai_frame_t *t = &ctx->rx_frame;
    memset(&t->header, 0, sizeof(t->header));
    t->header.id = f->id;
    t->header.dlc = f->dlc;
    t->header.ide = f->ide;
    t->header.rtr = f->rtr;
    t->header.fdf = f->fdf;
    t->header.brs = f->brs;
    t->header.esi = f->esi;
    t->header.timestamp = rx_timestamp(ctx, f->timestamp);
    memcpy(ctx->rx_data, f->data, f->len);
    t->buffer = ctx->rx_data;
    t->buffer_len = f->len;
    if (ctx->cbs.on_rx_done) {
        twai_rx_done_event_data_t ed = {};
        ctx->rx_pending = true;
        ctx->in_rx_cb = true;
        if (ctx->cbs.on_rx_done(&ctx->api_base, &ed, ctx->user_data)) {
            taskYIELD();
        }
        ctx->in_rx_cb = false;
        ctx->rx_pending = false;
    }
}

/* After the callback, so a waiter finds its effects in place. */
static void frame_finished(mcp_ctx_t *ctx) {
    if (atomic_fetch_sub(&ctx->outstanding, 1) == 1) {
        xEventGroupSetBits(ctx->events, EV_IDLE);
    }
}

static void ev_tx_done(void *arg, uint32_t seq, bool ok) {
    mcp_ctx_t *ctx = arg;
    const twai_frame_t *f = ctx->inflight[seq & MCP_SEQ_MASK];
    ctx->inflight[seq & MCP_SEQ_MASK] = NULL;
    if (f && ctx->cbs.on_tx_done) {
        twai_tx_done_event_data_t ed = {.is_tx_success = ok,
                                        .done_tx_frame = f};
        ctx->cbs.on_tx_done(&ctx->api_base, &ed, ctx->user_data);
    }
    if (f) {
        frame_finished(ctx);
    }
}

static void ev_state(void *arg, mcp_state_t old, mcp_state_t now) {
    mcp_ctx_t *ctx = arg;
    ESP_LOGD(TAG, "state %d -> %d", old, now);
    if (ctx->cbs.on_state_change) {
        twai_state_change_event_data_t ed = {.old_sta = to_twai_state(old),
                                             .new_sta = to_twai_state(now)};
        ctx->cbs.on_state_change(&ctx->api_base, &ed, ctx->user_data);
    }
}

static void ev_bus_error(void *arg, uint32_t berr) {
    mcp_ctx_t *ctx = arg;
    ctx->record.bus_err_num++;
    if (ctx->cbs.on_error) {
        twai_error_event_data_t ed = {};
        ed.err_flags.arb_lost = !!(berr & MCP_BERR_ARB_LOST);
        ed.err_flags.bit_err = !!(berr & MCP_BERR_BIT);
        ed.err_flags.form_err = !!(berr & (MCP_BERR_FORM | MCP_BERR_CRC));
        ed.err_flags.stuff_err = !!(berr & MCP_BERR_STUFF);
        ed.err_flags.ack_err = !!(berr & MCP_BERR_ACK);
        ctx->cbs.on_error(&ctx->api_base, &ed, ctx->user_data);
    }
}

static const mcp_events_t core_events = {
    .on_rx = ev_rx,
    .on_tx_done = ev_tx_done,
    .on_state = ev_state,
    .on_bus_error = ev_bus_error,
};

/* ------------------------------------------------------------------ */
/* Transmit path                                                       */
/* ------------------------------------------------------------------ */

static uint8_t frame_dlc(const twai_frame_t *f) {
    if (f->header.dlc) {
        return (uint8_t)f->header.dlc;
    }
    size_t len = f->buffer_len;
    if (!f->header.fdf) {
        return (uint8_t)(len > 8 ? 8 : len);
    }
    for (uint8_t dlc = 0; dlc <= TWAIFD_FRAME_MAX_DLC; dlc++) {
        if (mcp_dlc_to_len(dlc) >= len) {
            return dlc;
        }
    }
    return TWAIFD_FRAME_MAX_DLC;
}

static void to_core_frame(const twai_frame_t *f, mcp_frame_t *m) {
    memset(m, 0, sizeof(*m));
    m->id = f->header.id;
    m->ide = f->header.ide;
    m->rtr = f->header.rtr;
    m->fdf = f->header.fdf;
    m->brs = f->header.brs;
    m->esi = f->header.esi;
    m->dlc = frame_dlc(f);
    m->len = m->rtr ? 0 : mcp_dlc_to_len(m->dlc);
    if (!m->fdf && m->len > 8) {
        m->len = 8;
    }
    size_t copy = f->buffer_len < m->len ? f->buffer_len : m->len;
    if (copy && f->buffer) {
        memcpy(m->data, f->buffer, copy);
    }
}

static void report_failed(mcp_ctx_t *ctx, const twai_frame_t *f) {
    if (ctx->cbs.on_tx_done) {
        twai_tx_done_event_data_t ed = {.is_tx_success = false,
                                        .done_tx_frame = f};
        ctx->cbs.on_tx_done(&ctx->api_base, &ed, ctx->user_data);
    }
    frame_finished(ctx);
}

/* Frames moved to the chip between two looks at its receive FIFO. A push takes
 * about as long as a short frame at 1 Mbit/s, and the receive FIFO of an FD
 * node holds only 18: filling the transmit FIFO in one go loses frames on a
 * busy bus. This way an overload slows our own sending instead. */
#define TX_PER_PASS 2

/* Move queued frames into the chip FIFO while it has room. Lock held. Returns
 * whether it stopped at TX_PER_PASS, with more to do. */
static bool pump_tx(mcp_ctx_t *ctx) {
    const twai_frame_t *f;
    int pushed = 0;
    while (ctx->dev.started && !ctx->dev.parked &&
           xQueuePeek(ctx->txq, &f, 0) == pdTRUE) {
        if (pushed == TX_PER_PASS) {
            return true;
        }
        mcp_frame_t m;
        to_core_frame(f, &m);
        uint32_t seq;
        int ret = mcp_tx_push(&ctx->dev, &m, &seq);
        if (ret == MCP_ENOSPC) {
            break;
        }
        xQueueReceive(ctx->txq, &f, 0);
        if (ret != MCP_OK) {
            ESP_LOGW(TAG, "tx push failed (%d)", ret);
            report_failed(ctx, f);
            continue;
        }
        ctx->inflight[seq] = f;
        pushed++;
    }
    return false;
}

static void fail_queued(mcp_ctx_t *ctx) {
    const twai_frame_t *f;
    while (xQueueReceive(ctx->txq, &f, 0) == pdTRUE) {
        report_failed(ctx, f);
    }
}

/* ------------------------------------------------------------------ */
/* Worker and interrupt                                                */
/* ------------------------------------------------------------------ */

static void IRAM_ATTR int_isr(void *arg) {
    mcp_ctx_t *ctx = arg;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(ctx->task, &woken);
    if (woken) {
        portYIELD_FROM_ISR();
    }
}

static void worker(void *arg) {
    mcp_ctx_t *ctx = arg;
    for (;;) {
        bool poll = atomic_load(&ctx->enabled) &&
                    (ctx->dev.state == MCP_STATE_WARNING ||
                     ctx->dev.state == MCP_STATE_PASSIVE);
        ulTaskNotifyTake(pdTRUE,
                         poll ? pdMS_TO_TICKS(STATE_POLL_MS) : portMAX_DELAY);
        if (atomic_load(&ctx->stopping)) {
            break;
        }
        bool stuck = false;
        lock(ctx);
        if (atomic_load(&ctx->enabled)) {
            int idle_passes = 0; /* INT# low, but no frame moved */
            for (;;) {
                uint32_t rx_before = ctx->dev.stats.rx_frames;
                uint32_t tef_before = ctx->dev.tef_seq_next;
                int ret = mcp_service(&ctx->dev, &core_events, ctx);
                if (ret < 0) {
                    ESP_LOGW(TAG, "service failed (%d)", ret);
                }
                bool more = pump_tx(ctx);
                if (more) {
                    idle_passes = 0; /* frames moved */
                    continue;
                }
                if (ret <= 0 && gpio_get_level(ctx->int_gpio)) {
                    break; /* INT# released: the next event is a new edge */
                }
                if (ctx->dev.stats.rx_frames != rx_before ||
                    ctx->dev.tef_seq_next != tef_before) {
                    /* A busy bus, not a stuck line. Backing off here would
                     * overflow the receive FIFO within a tick. */
                    idle_passes = 0;
                } else if (++idle_passes >= SERVICE_PASSES) {
                    stuck = true;
                    break;
                }
            }
        }
        unlock(ctx);
        if (stuck) {
            /* INT# held low (no clock, or a flag that will not clear): back
             * off a tick, then try again, rather than spin. */
            vTaskDelay(1);
            xTaskNotifyGive(xTaskGetCurrentTaskHandle());
        }
    }
    xEventGroupSetBits(ctx->events, EV_EXITED);
    vTaskDelete(NULL);
}

static void kick(mcp_ctx_t *ctx) {
    if (xPortInIsrContext()) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(ctx->task, &woken);
        if (woken) {
            portYIELD_FROM_ISR();
        }
    } else {
        xTaskNotifyGive(ctx->task);
    }
}

/* ------------------------------------------------------------------ */
/* twai_node_base                                                      */
/* ------------------------------------------------------------------ */

static esp_err_t node_enable(twai_node_handle_t node) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    ESP_RETURN_ON_FALSE(!atomic_load(&ctx->enabled), ESP_ERR_INVALID_STATE, TAG,
                        "already enabled");
    lock(ctx);
    int ret = mcp_start(&ctx->dev, ctx->mode);
    if (ret == MCP_OK) {
        memset(ctx->inflight, 0, sizeof(ctx->inflight));
        ctx->record.bus_err_num = 0;
        atomic_store(&ctx->enabled, true);
    }
    unlock(ctx);
    ESP_RETURN_ON_ERROR(to_esp(ret), TAG, "start failed (%d)", ret);
    gpio_intr_enable(ctx->int_gpio);
    kick(ctx);
    return ESP_OK;
}

static esp_err_t node_disable(twai_node_handle_t node) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    ESP_RETURN_ON_FALSE(atomic_load(&ctx->enabled), ESP_ERR_INVALID_STATE, TAG,
                        "not enabled");
    gpio_intr_disable(ctx->int_gpio);
    lock(ctx);
    atomic_store(&ctx->enabled, false);
    int ret = mcp_stop(&ctx->dev, &core_events, ctx);
    fail_queued(ctx);
    unlock(ctx);
    return to_esp(ret);
}

static esp_err_t node_delete(twai_node_handle_t node) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    if (atomic_load(&ctx->enabled) && ctx->dev.parked) {
        node_disable(node); /* as on chip, a bus-off node can be deleted */
    }
    ESP_RETURN_ON_FALSE(!atomic_load(&ctx->enabled), ESP_ERR_INVALID_STATE, TAG,
                        "disable the node first");
    if (ctx->task) {
        atomic_store(&ctx->stopping, true);
        xTaskNotifyGive(ctx->task);
        xEventGroupWaitBits(ctx->events, EV_EXITED, pdFALSE, pdTRUE,
                            portMAX_DELAY);
    }
    if (ctx->isr_added) {
        gpio_intr_disable(ctx->int_gpio);
        gpio_isr_handler_remove(ctx->int_gpio);
    }
    if (ctx->spi) {
        spi_bus_remove_device(ctx->spi);
    }
    if (ctx->txq) {
        vQueueDelete(ctx->txq);
    }
    if (ctx->events) {
        vEventGroupDelete(ctx->events);
    }
    if (ctx->lock) {
        vSemaphoreDelete(ctx->lock);
    }
    free(ctx);
    return ESP_OK;
}

static esp_err_t node_register_cbs(twai_node_handle_t node,
                                   const twai_event_callbacks_t *cbs,
                                   void *user_data) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    ESP_RETURN_ON_FALSE(!atomic_load(&ctx->enabled), ESP_ERR_INVALID_STATE, TAG,
                        "register callbacks while disabled");
    lock(ctx);
    ctx->cbs = *cbs;
    ctx->user_data = user_data;
    unlock(ctx);
    return ESP_OK;
}

static bool to_core_timing(const twai_timing_advanced_config_t *a,
                           mcp_timing_t *t) {
    if (!a || a->brp < 1 || a->brp > 256) {
        return false;
    }
    t->brp = (uint16_t)a->brp;
    t->tseg1 = (uint16_t)(a->prop_seg + a->tseg_1);
    t->tseg2 = a->tseg_2;
    t->sjw = a->sjw ? a->sjw : 1;
    return true;
}

static esp_err_t
node_reconfig_timing(twai_node_handle_t node,
                     const twai_timing_advanced_config_t *bit,
                     const twai_timing_advanced_config_t *data) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    ESP_RETURN_ON_FALSE(!atomic_load(&ctx->enabled), ESP_ERR_INVALID_STATE, TAG,
                        "reconfigure timing while disabled");
    ESP_RETURN_ON_FALSE(!data || ctx->fd, ESP_ERR_NOT_SUPPORTED, TAG,
                        "node was created classic only");
    lock(ctx);
    mcp_timing_t nominal = ctx->dev.cfg.nominal, dt = ctx->dev.cfg.data;
    esp_err_t err = ESP_OK;
    if ((bit && !to_core_timing(bit, &nominal)) ||
        (data && !to_core_timing(data, &dt))) {
        err = ESP_ERR_INVALID_ARG;
    } else {
        err = to_esp(mcp_set_timing(&ctx->dev, &nominal, ctx->fd ? &dt : NULL));
    }
    unlock(ctx);
    return err;
}

static esp_err_t node_config_mask_filter(twai_node_handle_t node,
                                         uint8_t filter_id,
                                         const twai_mask_filter_config_t *cfg) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    ESP_RETURN_ON_FALSE(!atomic_load(&ctx->enabled), ESP_ERR_INVALID_STATE, TAG,
                        "configure filters while disabled");
    ESP_RETURN_ON_FALSE(filter_id < MCP_NUM_FILTERS, ESP_ERR_INVALID_ARG, TAG,
                        "filter id");
    ESP_RETURN_ON_FALSE(!cfg->dual_filter && !cfg->num_of_ids,
                        ESP_ERR_NOT_SUPPORTED, TAG,
                        "dual filters and id lists are not supported");
    lock(ctx);
    int ret = mcp_set_filter(&ctx->dev, filter_id, cfg->id, cfg->mask,
                             cfg->is_ext, true);
    unlock(ctx);
    return to_esp(ret);
}

static esp_err_t node_recover(twai_node_handle_t node) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    ESP_RETURN_ON_FALSE(atomic_load(&ctx->enabled), ESP_ERR_INVALID_STATE, TAG,
                        "not enabled");
    lock(ctx);
    int ret = mcp_recover(&ctx->dev, &core_events, ctx);
    unlock(ctx);
    ESP_RETURN_ON_FALSE(ret == MCP_OK, ESP_ERR_INVALID_STATE, TAG,
                        "node is not bus-off");
    kick(ctx);
    return ESP_OK;
}

static esp_err_t node_get_info(twai_node_handle_t node,
                               twai_node_status_t *status,
                               twai_node_record_t *record) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    if (status) {
        uint8_t tec = 0, rec = 0;
        lock(ctx);
        bool on = atomic_load(&ctx->enabled);
        if (on && !ctx->dev.parked) {
            mcp_get_trec(&ctx->dev, NULL, &tec, &rec);
        }
        status->state = on ? to_twai_state(ctx->dev.state) : TWAI_ERROR_BUS_OFF;
        unlock(ctx);
        status->tx_error_count = tec;
        status->rx_error_count = rec;
        status->tx_queue_remaining = uxQueueSpacesAvailable(ctx->txq);
    }
    if (record) {
        *record = ctx->record;
    }
    return ESP_OK;
}

static esp_err_t node_transmit(twai_node_handle_t node,
                               const twai_frame_t *frame, int timeout_ms) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    const twai_frame_header_t *h = &frame->header;
    ESP_RETURN_ON_FALSE_ISR(!ctx->listen_only, ESP_ERR_NOT_SUPPORTED, TAG,
                            "listen-only node");
    ESP_RETURN_ON_FALSE_ISR(atomic_load(&ctx->enabled) && !ctx->dev.parked,
                            ESP_ERR_INVALID_STATE, TAG,
                            "node is disabled or bus-off");
    ESP_RETURN_ON_FALSE_ISR(!h->fdf || ctx->fd, ESP_ERR_NOT_SUPPORTED, TAG,
                            "FD frame on a classic-only node");
    ESP_RETURN_ON_FALSE_ISR(
        (h->fdf || !h->brs) && !(h->fdf && h->rtr) &&
            h->dlc <= (h->fdf ? TWAIFD_FRAME_MAX_DLC : TWAI_FRAME_MAX_DLC) &&
            h->id <= (h->ide ? 0x1fffffffu : 0x7ffu) &&
            frame->buffer_len <=
                (h->fdf ? TWAIFD_FRAME_MAX_LEN : TWAI_FRAME_MAX_LEN),
        ESP_ERR_INVALID_ARG, TAG, "invalid frame");

    /* Counted before it is queued: the worker may finish it at once. */
    atomic_fetch_add(&ctx->outstanding, 1);
    if (xPortInIsrContext()) {
        BaseType_t woken = pdFALSE;
        if (xQueueSendFromISR(ctx->txq, &frame, &woken) != pdTRUE) {
            atomic_fetch_sub(&ctx->outstanding, 1);
            return ESP_ERR_TIMEOUT;
        }
        kick(ctx);
        if (woken) {
            portYIELD_FROM_ISR();
        }
        return ESP_OK;
    }
    /* From a callback (worker task) the queue cannot drain while we wait. */
    TickType_t ticks = in_worker(ctx)   ? 0
                       : timeout_ms < 0 ? portMAX_DELAY
                                        : pdMS_TO_TICKS(timeout_ms);
    if (xQueueSend(ctx->txq, &frame, ticks) != pdTRUE) {
        frame_finished(ctx);
        return ESP_ERR_TIMEOUT;
    }
    kick(ctx);
    return ESP_OK;
}

static esp_err_t node_wait_tx_done(twai_node_handle_t node, int timeout_ms) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    ESP_RETURN_ON_FALSE(atomic_load(&ctx->enabled), ESP_ERR_INVALID_STATE, TAG,
                        "not enabled");
    TickType_t left =
        timeout_ms < 0 ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    TimeOut_t start;
    vTaskSetTimeOutState(&start);
    for (;;) {
        /* Clear, then look: the last frame sets the bit after the count, so
         * one that finishes in between is not missed, and a bit left over
         * from earlier frames is not taken for this one. */
        xEventGroupClearBits(ctx->events, EV_IDLE);
        if (atomic_load(&ctx->outstanding) == 0) {
            xEventGroupSetBits(ctx->events, EV_IDLE); /* other waiters */
            return ESP_OK;
        }
        if (xTaskCheckForTimeOut(&start, &left) == pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
        xEventGroupWaitBits(ctx->events, EV_IDLE, pdFALSE, pdTRUE, left);
    }
}

static esp_err_t node_receive_isr(twai_node_handle_t node,
                                  twai_frame_t *rx_frame) {
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    ESP_RETURN_ON_FALSE_ISR(ctx->in_rx_cb && ctx->rx_pending,
                            ESP_ERR_INVALID_STATE, TAG,
                            "only inside on_rx_done");
    size_t n = ctx->rx_frame.buffer_len;
    if (n > rx_frame->buffer_len) {
        n = rx_frame->buffer_len;
    }
    if (n && rx_frame->buffer) {
        memcpy(rx_frame->buffer, ctx->rx_data, n);
    }
    rx_frame->header = ctx->rx_frame.header;
    rx_frame->buffer_len = n;
    ctx->rx_pending = false;
    return ESP_OK;
}

esp_err_t twai_mcp251xfd_get_stats(twai_node_handle_t node,
                                   twai_mcp251xfd_stats_t *s) {
    ESP_RETURN_ON_FALSE(node && s && node->enable == node_enable,
                        ESP_ERR_INVALID_ARG, TAG, "not an MCP251xFD node");
    mcp_ctx_t *ctx = __containerof(node, mcp_ctx_t, api_base);
    lock(ctx);
    const mcp_stats_t *c = &ctx->dev.stats;
    *s = (twai_mcp251xfd_stats_t){
        .crc_retries = c->crc_retries,
        .crc_failures = c->crc_failures,
        .write_crc_errs = c->write_crc_errs,
        .uinc_retries = c->uinc_retries,
        .rx_frames = c->rx_frames,
        .rx_overflows = c->rx_overflows,
        .rx_tail_resyncs = c->rx_tail_resyncs,
        .tx_frames = c->tx_frames,
        .tef_stale = c->tef_stale,
        .tef_resyncs = c->tef_resyncs,
        .ecc_sec = c->ecc_sec,
        .ecc_ded = c->ecc_ded,
        .rx_ecc_dropped = c->rx_ecc_dropped,
        .tx_ecc_repairs = c->tx_ecc_repairs,
        .tx_ecc_failures = c->tx_ecc_failures,
        .serr = c->serr,
        .mode_restores = c->mode_restores,
        .bus_errors = c->bus_errors,
        .devid = ctx->devid,
    };
    unlock(ctx);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* Factory                                                             */
/* ------------------------------------------------------------------ */

esp_err_t twai_new_node_mcp251xfd(spi_host_device_t bus,
                                  const twai_mcp251xfd_node_config_t *cfg,
                                  twai_node_handle_t *node_ret) {
    ESP_RETURN_ON_FALSE(cfg && node_ret, ESP_ERR_INVALID_ARG, TAG, "null arg");
    ESP_RETURN_ON_FALSE(GPIO_IS_VALID_GPIO(cfg->io_cfg.int_gpio),
                        ESP_ERR_INVALID_ARG, TAG, "int_gpio");
    ESP_RETURN_ON_FALSE(GPIO_IS_VALID_OUTPUT_GPIO(cfg->io_cfg.cs_gpio),
                        ESP_ERR_INVALID_ARG, TAG, "cs_gpio");
    uint32_t osc = cfg->oscillator_hz ? cfg->oscillator_hz : DEFAULT_OSC_HZ;
    ESP_RETURN_ON_FALSE(osc == 40000000 || osc == 20000000,
                        ESP_ERR_NOT_SUPPORTED, TAG,
                        "crystal must be 40 or 20 MHz");
    /* Erratum: SCK at most 0.85 * SYSCLK / 2. */
    uint32_t spi_max = osc / 40 * 17;
    uint32_t spi_hz =
        cfg->spi_clock_hz
            ? cfg->spi_clock_hz
            : (DEFAULT_SPI_HZ < spi_max ? DEFAULT_SPI_HZ : spi_max);
    ESP_RETURN_ON_FALSE(spi_hz <= spi_max, ESP_ERR_INVALID_ARG, TAG,
                        "spi_clock_hz above %" PRIu32, spi_max);
    ESP_RETURN_ON_FALSE(cfg->tx_queue_depth > 0 ||
                            cfg->flags.enable_listen_only,
                        ESP_ERR_INVALID_ARG, TAG, "tx_queue_depth");

    bool fd = cfg->data_timing.bitrate != 0;
    mcp_config_t core_cfg = {
        .osc_hz = osc,
        .fd = fd,
        .fail_retry_cnt = cfg->fail_retry_cnt,
    };
    ESP_RETURN_ON_FALSE(mcp_calc_nominal(osc, cfg->bit_timing.bitrate,
                                         cfg->bit_timing.sp_permill,
                                         &core_cfg.nominal) == MCP_OK,
                        ESP_ERR_INVALID_ARG, TAG,
                        "no timing for %" PRIu32 " bit/s",
                        cfg->bit_timing.bitrate);
    if (fd) {
        ESP_RETURN_ON_FALSE(mcp_calc_data(osc, cfg->data_timing.bitrate,
                                          cfg->data_timing.sp_permill,
                                          &core_cfg.data) == MCP_OK,
                            ESP_ERR_INVALID_ARG, TAG,
                            "no data timing for %" PRIu32 " bit/s",
                            cfg->data_timing.bitrate);
    }

    esp_err_t ret = ESP_OK;
    mcp_ctx_t *ctx = heap_caps_calloc(1, sizeof(*ctx),
                                      MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA |
                                          MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(ctx, ESP_ERR_NO_MEM, TAG, "no memory");
    ctx->int_gpio = cfg->io_cfg.int_gpio;
    ctx->fd = fd;
    ctx->listen_only = cfg->flags.enable_listen_only;
    ctx->ts_res_hz = cfg->timestamp_resolution_hz;
    ctx->mode = cfg->flags.enable_loopback      ? MCP_MODE_INT_LOOPBACK
                : cfg->flags.enable_listen_only ? MCP_MODE_LISTENONLY
                : fd                            ? MCP_MODE_MIXED
                                                : MCP_MODE_CAN2_0;
    ctx->dev.io =
        (mcp_io_t){.xfer = spi_xfer, .delay_us = spi_delay, .user = ctx};

    ctx->lock = xSemaphoreCreateRecursiveMutex();
    ctx->events = xEventGroupCreate();
    ctx->txq = xQueueCreate(cfg->tx_queue_depth ? cfg->tx_queue_depth : 1,
                            sizeof(const twai_frame_t *));
    ESP_GOTO_ON_FALSE(ctx->lock && ctx->events && ctx->txq, ESP_ERR_NO_MEM, err,
                      TAG, "no memory");
    xEventGroupSetBits(ctx->events, EV_IDLE);

    spi_device_interface_config_t dev_cfg = {
        .mode = 0,
        .clock_speed_hz = (int)spi_hz,
        .spics_io_num = cfg->io_cfg.cs_gpio,
        .queue_size = 1,
    };
    ESP_GOTO_ON_ERROR(spi_bus_add_device(bus, &dev_cfg, &ctx->spi), err, TAG,
                      "add SPI device");
    size_t max_transfer = 0; /* known only once the bus has a device */
    ESP_GOTO_ON_ERROR(spi_bus_get_max_transaction_len(bus, &max_transfer), err,
                      TAG, "SPI bus limit");
    ESP_GOTO_ON_FALSE(max_transfer >= MCP_SPI_BUF_SIZE, ESP_ERR_INVALID_ARG,
                      err, TAG, "SPI bus allows %u bytes, need %u (enable DMA)",
                      (unsigned)max_transfer, (unsigned)MCP_SPI_BUF_SIZE);

    int cret = mcp_reset(&ctx->dev, &ctx->devid);
    ESP_GOTO_ON_FALSE(cret == MCP_OK,
                      cret == MCP_ENODEV ? ESP_ERR_NOT_FOUND : ESP_FAIL, err,
                      TAG, "no MCP251xFD answered (%d)", cret);
    cret = mcp_configure(&ctx->dev, &core_cfg);
    ESP_GOTO_ON_FALSE(cret == MCP_OK, ESP_FAIL, err, TAG,
                      "configuration failed (%d)", cret);
    ESP_LOGI(TAG,
             "MCP251xFD ready: DEVID 0x%02" PRIx32 ", %s, %" PRIu32
             " bit/s%s, SPI %" PRIu32 " Hz",
             ctx->devid, fd ? "CAN FD" : "classic", cfg->bit_timing.bitrate,
             ctx->listen_only ? ", listen-only" : "", spi_hz);

    uint32_t prio =
        cfg->task_priority ? cfg->task_priority : configMAX_PRIORITIES - 2;
    BaseType_t core = cfg->task_core < 0 ? tskNO_AFFINITY : cfg->task_core;
    ESP_GOTO_ON_FALSE(xTaskCreatePinnedToCore(worker, "mcp251xfd", WORKER_STACK,
                                              ctx, prio, &ctx->task,
                                              core) == pdPASS,
                      ESP_ERR_NO_MEM, err, TAG, "worker task");

    gpio_config_t io = {
        .pin_bit_mask = BIT64(cfg->io_cfg.int_gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ESP_GOTO_ON_ERROR(gpio_config(&io), err, TAG, "INT gpio");
    esp_err_t isr = gpio_install_isr_service(0);
    ESP_GOTO_ON_FALSE(isr == ESP_OK || isr == ESP_ERR_INVALID_STATE, isr, err,
                      TAG, "gpio isr service");
    ESP_GOTO_ON_ERROR(gpio_isr_handler_add(ctx->int_gpio, int_isr, ctx), err,
                      TAG, "INT handler");
    ctx->isr_added = true;
    gpio_intr_disable(ctx->int_gpio);

    ctx->api_base.enable = node_enable;
    ctx->api_base.disable = node_disable;
    ctx->api_base.del = node_delete;
    ctx->api_base.config_mask_filter = node_config_mask_filter;
    ctx->api_base.config_range_filter = NULL;
    ctx->api_base.reconfig_timing = node_reconfig_timing;
    ctx->api_base.transmit = node_transmit;
    ctx->api_base.transmit_wait_done = node_wait_tx_done;
    ctx->api_base.receive_isr = node_receive_isr;
    ctx->api_base.recover = node_recover;
    ctx->api_base.register_cbs = node_register_cbs;
    ctx->api_base.get_info = node_get_info;
    *node_ret = &ctx->api_base;
    return ESP_OK;

err:
    node_delete(&ctx->api_base);
    return ret;
}
