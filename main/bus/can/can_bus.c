/* SPDX-License-Identifier: GPL-3.0-only */
#include "can_bus.h"
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "board_features.h"
#include "bus_tx.h"
#include "can_rate.h"
#include "driver/gpio.h"
#include "pinout.h"
#include "rx_config.h"
#if OPENDIAG_HAS_CAN1_MCP251XFD
#include "esp_twai_mcp251xfd.h"
#if OPENDIAG_HAS_CAN1
#error "CAN1 is either a transceiver on the TWAI controller or an MCP251xFD"
#endif
#endif

/* The interrupt queue is written from the receive interrupt, so it must be in
 * internal RAM. xQueueCreate() takes the default heap, which is internal while
 * SPIRAM malloc is off; if it is ever turned on, create the queue with
 * xQueueCreateWithCaps(MALLOC_CAP_INTERNAL) first. */
#if CONFIG_SPIRAM_USE_MALLOC
#error "the CAN interrupt queue must be allocated from internal RAM"
#endif

#define TAG "CANBUS"

/* CAN_RX_QUEUE_LEN, the depth of the interrupt queue, is set in rx_config.h.
 * The SLCAN front-end empties it every 2 ms and a bus of back-to-back minimum
 * length frames produces about 21 in that time; the depth is what lets the
 * J2534 link, which is slower, ride out a burst or a stall. */

/** How many frames the driver will hold for us behind the one in hardware. */
#define CAN_TX_QUEUE_LEN 4

/**
 * @brief Frames we own on the driver's behalf.
 *
 * twai_node_transmit() stores the pointer it is given; the driver reads
 * through it when the hardware frees up, and again if a bus-off recovery has
 * to restart the transmission. A frame built on the caller's stack would be
 * gone by then. So the frames live here, and a send takes the next slot.
 *
 * One more slot than the driver can be holding at once (CAN_TX_QUEUE_LEN
 * queued plus those in hardware) is what makes reuse safe: by the time the
 * round trip comes back to a slot, every one of those has been handed over
 * since, so the frame in it cannot still be in flight. The TWAI controller
 * holds one frame; an MCP251xFD has a FIFO.
 */
#if OPENDIAG_HAS_CAN1_MCP251XFD
#define CAN_TX_IN_HARDWARE TWAI_MCP251XFD_TX_FIFO_DEPTH
#else
#define CAN_TX_IN_HARDWARE 1
#endif
#define CAN_TX_POOL_LEN (CAN_TX_QUEUE_LEN + CAN_TX_IN_HARDWARE + 1)

/** How long a send waits for room when the driver is still busy. */
#define CAN_TX_TIMEOUT_MS 1000
/** The same for BUS_TX_WAIT_SHORT: several frames' time at any rate. */
#define CAN_TX_SHORT_MS 10

/* Longest payload: the FD capable controller sets it for every port. */
#if OPENDIAG_HAS_CAN1_MCP251XFD
#define CAN_DATA_MAX 64
#define CAN_PORT_COUNT 2
#else
#define CAN_DATA_MAX 8
#define CAN_PORT_COUNT 1
#endif

/* Queued by the receive interrupt. A classic port's queue holds items cut off
 * after eight data bytes, so an FD port is the only one paying for 64. */
typedef struct {
    uint32_t id; /* with CAN_EFF_FLAG and CAN_RTR_FLAG */
    uint32_t timestamp_us;
    uint32_t sequence;
    uint16_t status;
    uint8_t len; /* bytes; for a classic frame, the length code */
    uint8_t fd;  /* BUS_FD_* */
    uint8_t data[CAN_DATA_MAX];
} can_rx_record_t;
#define CAN_RX_RECORD_SIZE(data_len)                                           \
    (offsetof(can_rx_record_t, data) + (data_len))

/**
 * @brief One CAN port: a controller, its queues and its worker.
 *
 * Port 0 is the TWAI controller. Port 1 exists on a board whose CAN1 has a
 * controller of its own, and the two run independently of each other.
 */
typedef struct {
    /* The claim holder's ear on this bus; see bus_listener_t. */
    bus_listener_t listener;
    twai_node_handle_t can_node;
    bus_rx_epoch_t rx_epoch;
    QueueHandle_t rx_frame_queue;
    bool rx_overflow_pending;
    TaskHandle_t can_bus_task_handle;
    bool task_should_exit;
    _Atomic bool can_started;
    bool manual_recovery;
    /* Listen-only: the controller never drives a bit and the transceiver stays
     * silent, so an unknown bus can be probed at any rate without disturbing
     * it. */
    bool listen_only_active;
    bool fd; /* opened with a data bit rate */
    bool link_down_pending;
    portMUX_TYPE task_notify_lock;
    SemaphoreHandle_t task_exit_semaphore;

    twai_frame_t tx_pool[CAN_TX_POOL_LEN];
    uint8_t tx_pool_data[CAN_TX_POOL_LEN][CAN_DATA_MAX];
    unsigned tx_pool_next;
    /* The train position each pool slot carries, or -1. The TX-done interrupt
     * records each position's outcome, since a slot is reused within a train.
     * The pool's spare slots make that safe here too: a slot is retagged only
     * after the frame it last held has been completed in an earlier interrupt.
     */
    int8_t tx_pool_train[CAN_TX_POOL_LEN];
    uint32_t train_ended_us[BUS_TX_TRAIN_MAX];
    bool train_done[BUS_TX_TRAIN_MAX];
    bool train_ok[BUS_TX_TRAIN_MAX];

    /** Frames received with nowhere to put them. Nothing else counts these. */
    volatile uint32_t rx_dropped;
    /* Most frames the interrupt queue has held at once since it was created.
     * Written in the interrupt, read by the shell. */
    volatile uint32_t rx_queue_high;
    uint32_t tx_failed;
    uint32_t tx_completed_us;
    uint32_t bus_errors;
    uint32_t arbitration_lost;
    uint32_t bit_errors;
    uint32_t form_errors;
    uint32_t stuff_errors;
    uint32_t ack_errors;
    uint32_t unclassified_errors;
} can_port_t;

static can_port_t ports[CAN_PORT_COUNT] = {
    {.task_notify_lock = portMUX_INITIALIZER_UNLOCKED},
#if CAN_PORT_COUNT > 1
    {.task_notify_lock = portMUX_INITIALIZER_UNLOCKED},
#endif
};
#define CAN0_PORT (&ports[0])
#define CAN1_PORT (&ports[1])

/* Where a board has a second transceiver on the one TWAI controller: which of
 * the two port 0 is routed to at the next open. */
static bool aux_requested;

/* A board whose CAN0 transceiver has no silent input leaves PIN_CAN0_SILENT
 * undefined. There the controller is the only guard, and on this chip it is
 * not enough: in listen-only mode the TWAI controller still puts dominant bits
 * out when it sees errors, as at the wrong bit rate (ESP-IDF's
 * TWAI_LL_HAS_LOM_DOM_ISSUE; its REC = 128 workaround does not cover it, per
 * the WiCAN firmware's bench measurement of 445 error frames a second on a
 * 250k bus with a node listening at 500k). So on such a board a listen-only
 * node is opened with no TX pin at all, which the driver allows, and the pad
 * is held recessive as a plain GPIO. Nothing in the controller can then reach
 * the transceiver. */
#ifdef PIN_CAN0_SILENT
#define CAN_HAS_SILENT_PIN 1
static gpio_num_t silent_pin = PIN_CAN0_SILENT; /* transceiver in use */
#else
#define CAN_HAS_SILENT_PIN 0
#if OPENDIAG_HAS_CAN1
#error "a board with CAN1 must define PIN_CAN0_SILENT and PIN_CAN1_SILENT"
#endif
#endif

/* Silence port 0's transceiver, or let it drive the bus. A no-op on a board
 * without a silent input: there the TX pad routing does the job (see above). */
static void transceiver_silence(bool silent) {
#if CAN_HAS_SILENT_PIN
    gpio_set_level(silent_pin, silent ? 1 : 0);
#else
    (void)silent;
#endif
}

#if !CAN_HAS_SILENT_PIN
/* Take the CAN0 TX pad off the controller and hold it recessive (high). */
static void can_tx_pad_recessive(void) {
    gpio_reset_pin(PIN_CAN0_TX);
    gpio_set_level(PIN_CAN0_TX, 1);
    gpio_set_direction(PIN_CAN0_TX, GPIO_MODE_OUTPUT);
}
#endif
static bool can_error(twai_node_handle_t node,
                      const twai_error_event_data_t *event, void *ctx) {
    can_port_t *p = ctx;
    twai_error_flags_t errors = event->err_flags;
    if (errors.arb_lost)
        __atomic_fetch_add(&p->arbitration_lost, 1, __ATOMIC_RELAXED);
    errors.arb_lost = 0;
    /* IDF combines bus errors and normal arbitration losses in bus_err_num.
     * Empty flags can denote an unclassified bus error (e.g. CRC on S3). */
    if (errors.val || !event->err_flags.arb_lost)
        __atomic_fetch_add(&p->bus_errors, 1, __ATOMIC_RELAXED);
    if (errors.bit_err)
        __atomic_fetch_add(&p->bit_errors, 1, __ATOMIC_RELAXED);
    if (errors.form_err)
        __atomic_fetch_add(&p->form_errors, 1, __ATOMIC_RELAXED);
    if (errors.stuff_err)
        __atomic_fetch_add(&p->stuff_errors, 1, __ATOMIC_RELAXED);
    if (errors.ack_err)
        __atomic_fetch_add(&p->ack_errors, 1, __ATOMIC_RELAXED);
    if (!errors.bit_err && !errors.form_err && !errors.stuff_err &&
        !errors.ack_err && (errors.val || !event->err_flags.arb_lost))
        __atomic_fetch_add(&p->unclassified_errors, 1, __ATOMIC_RELAXED);
    return false;
}

static bool can_tx_done(twai_node_handle_t node,
                        const twai_tx_done_event_data_t *event, void *ctx) {
    can_port_t *p = ctx;
    uint32_t now = (uint32_t)esp_timer_get_time();
    __atomic_store_n(&p->tx_completed_us, now, __ATOMIC_RELEASE);
    if (!event->is_tx_success)
        __atomic_fetch_add(&p->tx_failed, 1, __ATOMIC_RELAXED);
    ptrdiff_t slot =
        event->done_tx_frame ? event->done_tx_frame - p->tx_pool : -1;
    if (slot >= 0 && slot < CAN_TX_POOL_LEN && p->tx_pool_train[slot] >= 0) {
        int position = p->tx_pool_train[slot];
        p->train_ended_us[position] = now;
        p->train_ok[position] = event->is_tx_success;
        __atomic_store_n(&p->train_done[position], true, __ATOMIC_RELEASE);
    }
    return false;
}

static const char *can_get_state_str(twai_error_state_t state) {
    switch (state) {
    case TWAI_ERROR_ACTIVE:
        return "error active";
    case TWAI_ERROR_WARNING:
        return "error warning";
    case TWAI_ERROR_PASSIVE:
        return "error passive";
    case TWAI_ERROR_BUS_OFF:
        /* The driver uses this for a node that was never started as well
         * as one the bus threw off, so it cannot be reported as either. */
        return "bus off or stopped";
    default:
        return "UNKNOWN";
    }
}

static int receive_record(can_port_t *p, can_rx_record_t *record,
                          TickType_t ticks_to_wait) {
    if (!p->can_started || record == NULL || p->rx_frame_queue == NULL) {
        return -1;
    }

    if (xQueueReceive(p->rx_frame_queue, record, ticks_to_wait) != pdTRUE) {
        return -1;
    }

    return 0;
}

int can_receive(struct can_frame *frame, TickType_t ticks_to_wait) {
    can_rx_record_t record;
    if (!frame || receive_record(CAN0_PORT, &record, ticks_to_wait))
        return -1;
    frame->id = record.id;
    frame->dlc = record.len;
    memcpy(frame->data, record.data, sizeof(frame->data));
    return 0;
}

/* Is @p len a payload a CAN FD frame can carry? The driver would round it up
 * and send bytes nobody asked for. */
static bool fd_length_ok(unsigned len) {
    if (len <= 8)
        return true;
    if (len <= 24)
        return len % 4 == 0;
    return len == 32 || len == 48 || len == 64;
}

/* Queue @p src behind any already queued; @p position is its place in a
 * train, or -1. Blocks up to @p wait_ms while the driver's queue is full. */
static int queue_msg(can_port_t *p, const bus_msg_t *src, int position,
                     int wait_ms) {
    if (!p->can_started || p->can_node == NULL) {
        return -1;
    }

    const bool fd = (src->fd & BUS_FD_FRAME) != 0;
    const bool rtr = (src->id & CAN_RTR_FLAG) != 0;
    if (fd && (!p->fd || rtr || !fd_length_ok(src->len))) {
        return -1;
    }

    /* Only one link may hold the CAN bus at a time, so there is one sender and
     * this index needs no lock. */
    twai_frame_t *msg = &p->tx_pool[p->tx_pool_next];
    uint8_t *data = p->tx_pool_data[p->tx_pool_next];
    /* The length code of a classic frame may legally exceed the eight bytes
     * it can hold. */
    size_t copy_len = (!fd && src->len > 8) ? 8 : src->len;

    memset(msg, 0, sizeof(*msg));
    msg->header.ide =
        (src->id & CAN_EFF_FLAG) ? 1 : 0; // Extended Frame Format (29bit ID)
    msg->header.id = src->id & (msg->header.ide ? CAN_EFF_MASK : CAN_SFF_MASK);
    msg->header.rtr = rtr; // remote transmission request
    msg->header.fdf = fd;
    msg->header.brs = fd && (src->fd & BUS_FD_BRS);

    msg->buffer = data;
    if (rtr) {
        /* A remote frame carries no data, but its length code still asks for
         * that many bytes back, so it has to be set rather than derived. */
        msg->header.dlc = copy_len;
        msg->buffer_len = 0;
    } else {
        memcpy(data, src->data, copy_len);
        msg->buffer_len = copy_len; /* the driver derives the length code */
    }

    /* Set before the driver can complete it and the interrupt read it. */
    p->tx_pool_train[p->tx_pool_next] = (int8_t)position;
    // TODO: do something smarter with the timeout.
    esp_err_t err = twai_node_transmit(p->can_node, msg, wait_ms);
    if (err != ESP_OK) {
        p->tx_pool_train[p->tx_pool_next] = -1;
        if (wait_ms == CAN_TX_TIMEOUT_MS)
            printf("Failed to transmit err=%d\n", err);
        return -1;
    }

    p->tx_pool_next = (p->tx_pool_next + 1) % CAN_TX_POOL_LEN;
    return 0;
}

int can_send(const struct can_frame *frame) {
    if (!frame)
        return -1;
    bus_msg_t msg;
    bus_msg_tx(&msg, frame->data, frame->dlc, frame->id);
    return queue_msg(CAN0_PORT, &msg, -1, CAN_TX_TIMEOUT_MS);
}

static void print_rx_stat(const can_port_t *p) {
    printf(
        "CAN interrupt queue: %lu frames deep, high water %lu, dropped %lu\n",
        (unsigned long)CAN_RX_QUEUE_LEN, (unsigned long)p->rx_queue_high,
        (unsigned long)p->rx_dropped);
}

static void print_stat(can_port_t *p) {
    if (!p->can_started || p->can_node == NULL) {
        ESP_LOGE(TAG, "CAN bus not initialized");
        return;
    }

    twai_node_status_t status = {0};
    twai_node_record_t record = {0};
    esp_err_t err = twai_node_get_info(p->can_node, &status, &record);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_node_get_info failed: %s", esp_err_to_name(err));
        return;
    }

    printf("CAN bus status info:\n");
    printf("state: %s\n", can_get_state_str(status.state));
    printf("tx_error_counter: %u\n", status.tx_error_count);
    printf("rx_error_counter: %u\n", status.rx_error_count);
    printf("tx_queue_free: %lu\n", status.tx_queue_remaining);
    printf("driver_error_events: %lu\n", record.bus_err_num);
    printf("bus_error_count: %lu\n",
           (unsigned long)__atomic_load_n(&p->bus_errors, __ATOMIC_RELAXED));
    printf(
        "arb_lost_count: %lu\n",
        (unsigned long)__atomic_load_n(&p->arbitration_lost, __ATOMIC_RELAXED));
    printf("bit_error_count: %lu\n",
           (unsigned long)__atomic_load_n(&p->bit_errors, __ATOMIC_RELAXED));
    printf("form_error_count: %lu\n",
           (unsigned long)__atomic_load_n(&p->form_errors, __ATOMIC_RELAXED));
    printf("stuff_error_count: %lu\n",
           (unsigned long)__atomic_load_n(&p->stuff_errors, __ATOMIC_RELAXED));
    printf("ack_error_count: %lu\n",
           (unsigned long)__atomic_load_n(&p->ack_errors, __ATOMIC_RELAXED));
    printf("unclassified_error_count: %lu\n",
           (unsigned long)__atomic_load_n(&p->unclassified_errors,
                                          __ATOMIC_RELAXED));
    printf("tx_failed_count: %lu\n",
           (unsigned long)__atomic_load_n(&p->tx_failed, __ATOMIC_RELAXED));
    printf("rx_dropped: %lu\n", (unsigned long)p->rx_dropped);
    print_rx_stat(p);
#if OPENDIAG_HAS_CAN1_MCP251XFD
    twai_mcp251xfd_stats_t chip;
    if (p == CAN1_PORT &&
        twai_mcp251xfd_get_stats(p->can_node, &chip) == ESP_OK) {
        printf("controller: rx overflow %lu, RAM errors %lu/%lu (rx dropped "
               "%lu, tx repaired %lu, gave up %lu), SPI retries %lu\n",
               (unsigned long)chip.rx_overflows, (unsigned long)chip.ecc_sec,
               (unsigned long)chip.ecc_ded, (unsigned long)chip.rx_ecc_dropped,
               (unsigned long)chip.tx_ecc_repairs,
               (unsigned long)chip.tx_ecc_failures,
               (unsigned long)chip.crc_retries);
    }
#endif
}

void can_print_stat(void) {
#if CAN_PORT_COUNT > 1
    /* Whatever is open; CAN0's "not initialized" if neither is. */
    if (CAN1_PORT->can_started) {
        if (CAN0_PORT->can_started) {
            printf("CAN0:\n");
            print_stat(CAN0_PORT);
        }
        printf("CAN1:\n");
        print_stat(CAN1_PORT);
        return;
    }
#endif
    print_stat(CAN0_PORT);
}

void can_print_rx_stat(void) {
    print_rx_stat(CAN0_PORT);
#if CAN_PORT_COUNT > 1
    printf("CAN1: ");
    print_rx_stat(CAN1_PORT);
#endif
}

/**
 * @brief A frame arrived. Runs in the driver's interrupt.
 *
 * The only place a received frame can be read from - the driver hands it over
 * here or not at all, so this cannot defer the read to the worker task.
 */
static bool can_rx_done(twai_node_handle_t node,
                        const twai_rx_done_event_data_t *edata, void *ctx) {
    can_port_t *p = ctx;
    BaseType_t task_woken = pdFALSE;
    can_rx_record_t record = {.timestamp_us = (uint32_t)esp_timer_get_time()};
    twai_frame_t rx = {
        .buffer = record.data,
        .buffer_len = p->fd ? CAN_DATA_MAX : 8,
    };

    if (twai_node_receive_from_isr(node, &rx) != ESP_OK) {
        return false;
    }

    record.id = rx.header.id;
    record.id |= rx.header.ide ? CAN_EFF_FLAG : 0;
    record.id |= rx.header.rtr ? CAN_RTR_FLAG : 0;
    if (rx.header.fdf) {
        record.fd = BUS_FD_FRAME | (rx.header.brs ? BUS_FD_BRS : 0) |
                    (rx.header.esi ? BUS_FD_ESI : 0);
        record.len = (uint8_t)rx.buffer_len;
    } else {
        record.len = rx.header.dlc;
    }
    record.status = p->rx_overflow_pending ? BUS_RX_BUFFER_OVERFLOW : 0;

    /* No waiting here, and nothing that could wait: a client that has stopped
     * draining the queue must cost frames, not the interrupt. */
    record.sequence = bus_rx_next(&p->rx_epoch);
    if (xQueueSendFromISR(p->rx_frame_queue, &record, &task_woken) != pdTRUE) {
        bus_rx_lost(&p->rx_epoch, record.sequence);
        p->rx_dropped++;
        p->rx_overflow_pending = true;
    } else {
        p->rx_overflow_pending = false;
        UBaseType_t waiting = uxQueueMessagesWaitingFromISR(p->rx_frame_queue);

        if (waiting > p->rx_queue_high)
            p->rx_queue_high = waiting;
    }
    bus_notify_from_isr(&p->listener, &task_woken);

    return task_woken == pdTRUE;
}

/**
 * @brief The controller changed error state. Runs in the driver's interrupt.
 *
 * Both edges of a bus-off are worth waking the worker for: the way in, because
 * recovery has to be asked for and asking is not an interrupt-safe call, and
 * the way out, because that is the only notice anybody gets that the bus came
 * back. Recovery finishing needs nothing from us - the controller returns to
 * error-active on its own after 128 runs of 11 recessive bits, and the driver
 * restarts whatever transmissions were queued when it does.
 *
 * The worker reads the state for itself rather than being told which edge this
 * was, so two notifications collapsing into one wakeup cannot lose a recovery.
 */
static bool can_state_change(twai_node_handle_t node,
                             const twai_state_change_event_data_t *edata,
                             void *ctx) {
    can_port_t *p = ctx;
    BaseType_t task_woken = pdFALSE;
    bool crossed = (edata->new_sta == TWAI_ERROR_BUS_OFF) ||
                   (edata->old_sta == TWAI_ERROR_BUS_OFF);
    if (p->manual_recovery && edata->new_sta == TWAI_ERROR_BUS_OFF) {
        __atomic_store_n(&p->link_down_pending, true, __ATOMIC_RELEASE);
        /* A bus that is off delivers nothing else that would tell anyone. */
        bus_notify_from_isr(&p->listener, &task_woken);
    }

    portENTER_CRITICAL_ISR(&p->task_notify_lock);
    if (crossed && !__atomic_load_n(&p->task_should_exit, __ATOMIC_ACQUIRE) &&
        p->can_bus_task_handle != NULL) {
        vTaskNotifyGiveFromISR(p->can_bus_task_handle, &task_woken);
    }
    portEXIT_CRITICAL_ISR(&p->task_notify_lock);

    return task_woken == pdTRUE;
}

/**
 * @brief Recovers the controller when the bus has thrown it off.
 *
 * All that is left of what used to be a polling loop: reception and the error
 * states both arrive as interrupts now. The wait has a timeout only so that a
 * teardown does not have to wake it.
 */
static void can_bus_task(void *param) {
    can_port_t *p = param;
    while (!__atomic_load_n(&p->task_should_exit, __ATOMIC_ACQUIRE)) {
        twai_node_status_t status = {0};
        esp_err_t err;

        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)) == 0) {
            continue;
        }

        if (__atomic_load_n(&p->task_should_exit, __ATOMIC_ACQUIRE)) {
            break;
        }

        if (twai_node_get_info(p->can_node, &status, NULL) != ESP_OK) {
            continue;
        }

        if (status.state != TWAI_ERROR_BUS_OFF) {
            ESP_LOGI(TAG, "Bus Recovered");
            continue;
        }

        ESP_LOGE(TAG, "Bus Off state");
        if (p->manual_recovery)
            continue;
        ESP_LOGI(TAG, "Initiate bus recovery");

        err = twai_node_recover(p->can_node);
        if (err != ESP_OK) {
            /* INVALID_STATE here means the node was disabled rather than
             * thrown off, which a teardown does on its way past. */
            ESP_LOGW(TAG, "twai_node_recover failed: %s", esp_err_to_name(err));
        }
    }

    ESP_LOGI(TAG, "CAN bus task exiting gracefully");

    xSemaphoreGive(p->task_exit_semaphore);
    vTaskDelete(NULL);
}

/**
 * @brief Release everything can_bus_setup() claimed, in reverse.
 *
 * Shared with the setup failure path, so it has to tolerate a half built
 * driver: every step is guarded by whether that step ever happened.
 *
 * The caller must have stopped can_bus_task() first - it is the only other
 * thing that touches the controller.
 */
static esp_err_t can_bus_release(can_port_t *p) {
    if (p->can_node != NULL) {
        esp_err_t err;
        twai_node_status_t status = {0};

        err = twai_node_get_info(p->can_node, &status, NULL);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "twai_node_get_info failed: %s",
                     esp_err_to_name(err));
            return err;
        }

        if (status.state != TWAI_ERROR_BUS_OFF) {
            err = twai_node_disable(p->can_node);
            /* Bus-off can occur after the status read. */
            if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
                ESP_LOGW(TAG, "twai_node_disable failed: %s",
                         esp_err_to_name(err));
                return err;
            }
        }

        err = twai_node_delete(p->can_node);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "twai_node_delete failed: %s", esp_err_to_name(err));
            return err;
        }
        p->can_node = NULL;
    }

    if (p->task_exit_semaphore != NULL) {
        vSemaphoreDelete(p->task_exit_semaphore);
        p->task_exit_semaphore = NULL;
    }

    if (p->rx_frame_queue != NULL) {
        vQueueDelete(p->rx_frame_queue);
        p->rx_frame_queue = NULL;
    }
    return ESP_OK;
}

/**
 * @brief Ask can_bus_task() to leave, and wait for it to say that it has.
 */
static esp_err_t can_bus_stop_task(can_port_t *p) {
    /* Drain notifications before the worker can delete its task handle. */
    portENTER_CRITICAL(&p->task_notify_lock);
    __atomic_store_n(&p->task_should_exit, true, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&p->task_notify_lock);

    if (p->can_bus_task_handle == NULL)
        return ESP_OK;
    if (xSemaphoreTake(p->task_exit_semaphore, pdMS_TO_TICKS(1000)) != pdTRUE) {
        ESP_LOGE(TAG, "worker did not exit; resources retained");
        return ESP_ERR_TIMEOUT;
    }
    p->can_bus_task_handle = NULL;
    return ESP_OK;
}

/**
 * @brief Where the bit is sampled, in permille of the bit time.
 *
 * The driver picks its own if this is left at zero, and would pick differently
 * from the legacy timing tables this firmware was tested against: 80% at
 * 500 kbit/s and 87.5% below it, where the old macros used 75% everywhere
 * except 50 kbit/s. Both are defensible and the difference only shows on a
 * long or noisy bus, but a port is the wrong place to change how the adapter
 * sits on somebody's vehicle. These are the old numbers.
 */
static uint16_t can_sample_point_permille(int baud_rate) {
    return (baud_rate == 50000) ? 800 : 750;
}

#if OPENDIAG_HAS_CAN1_MCP251XFD
/* CAN1 on the MCP251xFD. Its callbacks run in the driver's task rather than an
 * interrupt; the FromISR calls in them are valid there too. */
static esp_err_t new_node_can1(int baud_rate, uint32_t data_rate,
                               bool listen_only, twai_node_handle_t *node) {
    static bool spi_ready;
    if (!spi_ready) {
        const spi_bus_config_t bus = {
            .sclk_io_num = PIN_CAN1_SCK,
            .mosi_io_num = PIN_CAN1_MOSI,
            .miso_io_num = PIN_CAN1_MISO,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
        };
        esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
        if (err != ESP_OK)
            return err;
        spi_ready = true;
    }
    const twai_mcp251xfd_node_config_t cfg = {
        .io_cfg = {.cs_gpio = PIN_CAN1_CS, .int_gpio = PIN_CAN1_INT},
        .bit_timing = {.bitrate = (uint32_t)baud_rate,
                       .sp_permill = can_sample_point_permille(baud_rate)},
        .data_timing = {.bitrate = data_rate}, /* 0: classic only */
        .fail_retry_cnt = -1,                  /* as CAN0, below */
        .tx_queue_depth = CAN_TX_QUEUE_LEN,
        .task_core = -1,
        .flags.enable_listen_only = listen_only,
    };
    return twai_new_node_mcp251xfd(SPI2_HOST, &cfg, node);
}
#endif

void can_bus_quiet(void) {
#if !CAN_HAS_SILENT_PIN
    /* Until CAN0 is first opened nothing else drives its transceiver. */
    can_tx_pad_recessive();
#endif
#if OPENDIAG_HAS_CAN1_MCP251XFD
    /* The controller keeps running through a reset of this chip: one that was
     * open when the firmware crashed is still acknowledging frames, and may
     * be sending. Creating a node resets it into configuration mode. */
    twai_node_handle_t node = NULL;
    esp_err_t err = CAN1_PORT->can_node ? ESP_ERR_INVALID_STATE
                                        : new_node_can1(500000, 0, true, &node);
    if (err == ESP_OK)
        err = twai_node_delete(node);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "CAN1 controller: %s", esp_err_to_name(err));
#endif
}

/* Create port 0's node on the TWAI controller. */
static esp_err_t new_node_can0(can_port_t *p, int baud_rate, bool listen_only) {
    twai_onchip_node_config_t node_config = {
        .io_cfg =
            {
#if OPENDIAG_HAS_CAN1
                .tx = aux_requested ? PIN_CAN1_TX : PIN_CAN0_TX,
                .rx = aux_requested ? PIN_CAN1_RX : PIN_CAN0_RX,
#elif CAN_HAS_SILENT_PIN
                .tx = PIN_CAN0_TX,
                .rx = PIN_CAN0_RX,
#else
                /* No silent input: a listen-only node gets no TX pin. */
                .tx = listen_only ? GPIO_NUM_NC : PIN_CAN0_TX,
                .rx = PIN_CAN0_RX,
#endif
                .quanta_clk_out = GPIO_NUM_NC,
                .bus_off_indicator = GPIO_NUM_NC,
            },
        .bit_timing =
            {
                .bitrate = (uint32_t)baud_rate,
                .sp_permill = can_sample_point_permille(baud_rate),
            },
        .tx_queue_depth = CAN_TX_QUEUE_LEN,
        /* Retry forever, which is what the old driver did and what the
         * teardown path is written around: transmitting into a bus with no ECU
         * answering is what drives the controller to bus-off, and the ELM327
         * protocol search depends on getting there rather than on being told
         * about a single failed frame. */
        .fail_retry_cnt = -1,
        .flags.enable_listen_only = listen_only,
    };
#if !CAN_HAS_SILENT_PIN
    /* The node takes the pad over when it has a TX pin; when it has none, the
     * pad must already be recessive and stay that way. */
    can_tx_pad_recessive();
#endif
    return twai_new_node_onchip(&node_config, &p->can_node);
}

static esp_err_t port_close(can_port_t *p);

static esp_err_t can_setup(can_port_t *p, const bus_cfg_t *cfg) {
    const int baud_rate = (int)cfg->bitrate;
    bool listen_only = cfg->listen_only;
    esp_err_t err;

    if (p->can_bus_task_handle || p->can_node || p->rx_frame_queue ||
        p->task_exit_semaphore) {
        ESP_LOGW(TAG, "CAN bus already initialized, call teardown first");
        return ESP_ERR_INVALID_STATE;
    }

    if (baud_rate < 0 || !can_rate_supported((uint32_t)baud_rate)) {
        ESP_LOGE(TAG, "Unsupported CAN baud rate %d\n", baud_rate);
        return ESP_ERR_INVALID_ARG;
    }
    if (cfg->data_bitrate) {
        if (p == CAN0_PORT)
            return ESP_ERR_NOT_SUPPORTED; /* the TWAI controller is classic */
        if (!can_data_rate_supported(cfg->data_bitrate))
            return ESP_ERR_INVALID_ARG;
    }
    /* AUX_CAN is for tapping a bus that is not on the OBD socket (a C-CAN
     * with the engine and ABS on it): never drive it, whatever the client
     * asked for. */
#if OPENDIAG_HAS_CAN1
    if (aux_requested)
        listen_only = true;
    silent_pin = aux_requested ? PIN_CAN1_SILENT : PIN_CAN0_SILENT;
#elif CAN_HAS_SILENT_PIN
    silent_pin = PIN_CAN0_SILENT; /* no CAN1 on this board */
#endif
    p->manual_recovery = cfg->manual_recovery;
    p->fd = cfg->data_bitrate != 0;
    p->listen_only_active = listen_only;
    __atomic_store_n(&p->link_down_pending, false, __ATOMIC_RELAXED);

    ESP_LOGI(TAG, "Init CAN driver\n");

    /* Deep enough to hold what a saturated 500 kbit/s bus delivers between two
     * drains by the client above: the SLCAN front-end empties this every 2 ms,
     * and a bus of back-to-back minimum length frames produces about 21 in
     * that time. */
    p->rx_overflow_pending = false;
    memset(&p->rx_epoch, 0, sizeof(p->rx_epoch));
    p->rx_frame_queue = xQueueCreate(
        CAN_RX_QUEUE_LEN, CAN_RX_RECORD_SIZE(p->fd ? CAN_DATA_MAX : 8));
    p->task_exit_semaphore = xSemaphoreCreateBinary();
    if (p->rx_frame_queue == NULL || p->task_exit_semaphore == NULL) {
        ESP_LOGE(
            TAG,
            "Failed to create the RX frame queue or the task exit semaphore");
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    // Reset task exit flag
    __atomic_store_n(&p->task_should_exit, false, __ATOMIC_RELEASE);
    p->tx_pool_next = 0;
    memset(p->tx_pool_train, -1, sizeof(p->tx_pool_train));
    p->rx_dropped = 0;
    p->rx_queue_high = 0;
    __atomic_store_n(&p->tx_failed, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&p->bus_errors, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&p->arbitration_lost, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&p->bit_errors, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&p->form_errors, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&p->stuff_errors, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&p->ack_errors, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&p->unclassified_errors, 0, __ATOMIC_RELAXED);

    /* A bus that will not come up is a protocol the client cannot have, not a
     * reason to restart the adapter: vif_bus_open() turns any error here into
     * an ELM327 protocol failure, and the search moves on to the next one. */
#if OPENDIAG_HAS_CAN1_MCP251XFD
    if (p == CAN1_PORT)
        err = new_node_can1(baud_rate, cfg->data_bitrate, listen_only,
                            &p->can_node);
    else
#endif
        err = new_node_can0(p, baud_rate, listen_only);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "creating the CAN node failed: %s", esp_err_to_name(err));
        p->can_node = NULL;
        goto fail;
    }

    /* No filter is configured: the hardware accepts every ID until one is,
     * which is what an OBD adapter wants. */

    const twai_event_callbacks_t callbacks = {
        .on_rx_done = can_rx_done,
        .on_tx_done = can_tx_done,
        .on_error = can_error,
        .on_state_change = can_state_change,
    };
    err = twai_node_register_event_callbacks(p->can_node, &callbacks, p);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_node_register_event_callbacks failed: %s",
                 esp_err_to_name(err));
        goto fail;
    }

    /* The worker has to exist before the node is enabled: a bus-off can arrive
     * with the first frame, and the interrupt has nothing to wake without it.
     */
    BaseType_t task_result = xTaskCreate(can_bus_task, "canbus", 4096, p, 5,
                                         &p->can_bus_task_handle);
    if (task_result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create CAN bus task");
        p->can_bus_task_handle = NULL;
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    err = twai_node_enable(p->can_node);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_node_enable failed: %s", esp_err_to_name(err));
        goto fail;
    }

    /* Let the transceiver drive the bus. Active high, so low is not silent.
     * In listen-only it stays silent: a second guard besides the controller. */
    if (p == CAN0_PORT)
        transceiver_silence(listen_only);
    p->can_started = true;

    ESP_LOGI(TAG, "Init CAN driver - Done!\n");

    return ESP_OK;

fail: {
    esp_err_t cleanup = port_close(p);
    if (cleanup != ESP_OK) {
        ESP_LOGE(TAG, "startup cleanup incomplete: %s",
                 esp_err_to_name(cleanup));
    }
}
    return err;
}

static esp_err_t port_close(can_port_t *p) {
    p->can_started = false;
    if (p == CAN0_PORT)
        transceiver_silence(true);

    esp_err_t err = can_bus_stop_task(p);
    if (err != ESP_OK)
        return err;
    err = can_bus_release(p);
#if !CAN_HAS_SILENT_PIN
    /* Once the node is gone the pad is ours again: hold it recessive rather
     * than leave it to whatever the driver released it as. */
    if (p == CAN0_PORT && p->can_node == NULL)
        can_tx_pad_recessive();
#endif
    if (err == ESP_OK)
        ESP_LOGI(TAG, "Teardown CAN driver - Done!");
    return err;
}

/* ------------------------------------------------------------------ *
 * The bus interface
 *
 * CAN behind the same vtable as the byte buses. A frame is an id and a
 * payload, which is exactly what bus_msg_t carries, so there is nothing to
 * translate: the length code goes in len, the id and its flags in id.
 * ------------------------------------------------------------------ */

esp_err_t can_bus_setup(int baud_rate) {
    if (baud_rate < 0)
        return ESP_ERR_INVALID_ARG;
    return can_setup(CAN0_PORT, &(bus_cfg_t){.bitrate = (uint32_t)baud_rate});
}

esp_err_t can_bus_teardown(void) { return port_close(CAN0_PORT); }

esp_err_t can_bus_use_aux(bool aux) {
    /* The pins are taken at open; switching under an open bus would leave
     * the wrong transceiver un-silenced at close. */
    if (CAN0_PORT->can_node)
        return ESP_ERR_INVALID_STATE;
#if !OPENDIAG_HAS_CAN1
    /* No second transceiver on this controller: refuse before touching state.
     */
    if (aux)
        return ESP_ERR_NOT_SUPPORTED;
#endif
    aux_requested = aux;
    return ESP_OK;
}

bool can_bus_aux(void) { return aux_requested; }

static esp_err_t can_ops_open(can_port_t *p, const bus_cfg_t *cfg) {
    /* The controller takes its rate at install time and cannot be retimed
     * while up, so a claim without one is refused here rather than later. */
    if (!cfg || cfg->bitrate == 0) {
        ESP_LOGE(TAG, "CAN needs a bit rate");
        return ESP_ERR_INVALID_ARG;
    }

    return can_setup(p, cfg);
}

/* Wait for everything queued to leave. An unresolved transmission aborts. */
static int wait_tx_done(can_port_t *p, bus_tx_control_t *control) {
    esp_err_t err =
        twai_node_transmit_wait_all_done(p->can_node, CAN_TX_TIMEOUT_MS);
    /* Completion may race the end of the blocking wait. */
    if (err != ESP_OK)
        err = twai_node_transmit_wait_all_done(p->can_node, 0);
    if (err == ESP_OK)
        return 0;
    /* Silence queued frames now. Managed TX leaves RX storage alive until the
     * owner joins this worker and closes the node. */
    p->can_started = false;
    /* Without a silent input, disabling the node is what silences it: a
     * controller in reset mode holds its TX output recessive. */
    if (p == CAN0_PORT)
        transceiver_silence(true);
    esp_err_t cleanup =
        control ? twai_node_disable(p->can_node) : port_close(p);
    if (cleanup != ESP_OK)
        ESP_LOGE(TAG, "TX abort cleanup failed: %s", esp_err_to_name(cleanup));
    return BUS_ERR_TX_ABORTED;
}

static int can_ops_send_controlled(can_port_t *p, const bus_msg_t *msg,
                                   uint32_t flags, bus_tx_control_t *control) {
    if (p->listen_only_active)
        return BUS_ERR_TX_FAILED;
    int admission = bus_tx_admit(control, bus_rx_sequence(&p->rx_epoch),
                                 (uint32_t)esp_timer_get_time());
    if (admission)
        return admission;
    uint32_t failures = __atomic_load_n(&p->tx_failed, __ATOMIC_RELAXED);
    int wait_ms = (flags & BUS_TX_NO_WAIT)      ? 0
                  : (flags & BUS_TX_WAIT_SHORT) ? CAN_TX_SHORT_MS
                                                : CAN_TX_TIMEOUT_MS;
    if (queue_msg(p, msg, -1, wait_ms) != 0)
        return BUS_ERR_TX_FAILED;
    if (control || (flags & BUS_TX_WAIT_DONE)) {
        int rc = wait_tx_done(p, control);
        if (rc)
            return rc;
        if (__atomic_load_n(&p->tx_failed, __ATOMIC_RELAXED) != failures)
            return BUS_ERR_TX_FAILED;
        bus_tx_end(control,
                   __atomic_load_n(&p->tx_completed_us, __ATOMIC_ACQUIRE));
    }
    return 0;
}

/*
 * Keep the controller's queue full so the frames leave back to back, with
 * none of the per-frame hand-offs between tasks. The driver keeps them in
 * order, so the frames that went out are a prefix of the train.
 */
static int can_ops_send_train(can_port_t *p, const bus_msg_t *msgs,
                              unsigned count, bus_tx_control_t *control,
                              bus_tx_train_t *train) {
    train->sent = 0;
    if (p->listen_only_active)
        return BUS_ERR_TX_FAILED;
    if (!count || count > BUS_TX_TRAIN_MAX)
        return BUS_ERR_BAD_ARG;
    int admission = bus_tx_admit(control, bus_rx_sequence(&p->rx_epoch),
                                 (uint32_t)esp_timer_get_time());
    if (admission)
        return admission;

    unsigned queued = 0;
    for (unsigned i = 0; i < count; i++)
        __atomic_store_n(&p->train_done[i], false, __ATOMIC_RELAXED);
    while (queued < count && !bus_tx_stopped(control)) {
        if (queue_msg(p, &msgs[queued], (int)queued, CAN_TX_TIMEOUT_MS) != 0)
            break;
        queued++;
    }
    int rc = queued ? wait_tx_done(p, control) : 0;
    for (unsigned i = 0; i < CAN_TX_POOL_LEN; i++)
        p->tx_pool_train[i] = -1;

    while (train->sent < queued &&
           __atomic_load_n(&p->train_done[train->sent], __ATOMIC_ACQUIRE) &&
           p->train_ok[train->sent]) {
        train->ended_us[train->sent] = p->train_ended_us[train->sent];
        train->sent++;
    }
    if (train->sent)
        bus_tx_end(control, train->ended_us[train->sent - 1]);
    if (rc)
        return rc;
    if (train->sent < queued)
        return BUS_ERR_TX_FAILED;
    if (queued < count)
        return bus_tx_stopped(control) ? BUS_ERR_CANCELLED : BUS_ERR_TX_FAILED;
    return 0;
}

static int can_ops_recv(can_port_t *p, bus_msg_t *msg, TickType_t wait) {
    can_rx_record_t record;
    size_t len;

    if (__atomic_exchange_n(&p->link_down_pending, false, __ATOMIC_ACQUIRE)) {
        msg->len = 0;
        msg->status = BUS_RX_LINK_DOWN;
        msg->timestamp_us = (uint32_t)esp_timer_get_time();
        return 0;
    }

    if (receive_record(p, &record, wait) != 0) {
        if (bus_rx_take_loss(&p->rx_epoch, msg)) {
            msg->timestamp_us = (uint32_t)esp_timer_get_time();
            return 0;
        }
        return BUS_ERR_TIMEOUT;
    }

    len = (!record.fd && record.len > 8) ? 8 : record.len;
    if (record.id & CAN_RTR_FLAG) {
        len = 0;
    }
    if (msg->cap < len) {
        return BUS_ERR_NO_SPACE;
    }

    memcpy(msg->data, record.data, len);
    msg->id = record.id;
    msg->len = record.len;
    msg->fd = record.fd;
    msg->timestamp_us = record.timestamp_us;
    msg->sequence = record.sequence;
    msg->status = record.status;

    return (int)len;
}

static int can_ops_ioctl(can_port_t *p, bus_ioctl_t id) {
    if (id != BUS_IOCTL_BUS_ON)
        return BUS_ERR_UNSUPPORTED;
    if (!p->can_started || !p->can_node)
        return BUS_ERR_NOT_READY;
    twai_node_status_t status;
    if (twai_node_get_info(p->can_node, &status, NULL) != ESP_OK)
        return BUS_ERR_INIT;
    if (status.state != TWAI_ERROR_BUS_OFF)
        return 0;
    if (twai_node_recover(p->can_node) != ESP_OK)
        return BUS_ERR_INIT;
    for (unsigned i = 0; i < 100; i++) {
        if (twai_node_get_info(p->can_node, &status, NULL) == ESP_OK &&
            status.state != TWAI_ERROR_BUS_OFF)
            return 0;
        vTaskDelay(pdMS_TO_TICKS(1) ? pdMS_TO_TICKS(1) : 1);
    }
    return BUS_ERR_INIT;
}

/*
 * bus_ops_t has no context argument, so each port gets its own functions.
 *
 * set_param and get_param stay NULL: the rate is fixed at open and
 * the rest of bus_param_t is byte bus timing. The generic calls answer
 * BUS_ERR_UNSUPPORTED for them, which is the honest answer. Statistics come
 * from the controller instead, through can_print_stat().
 */
#define CAN_PORT_OPS(ops, prefix, port, label)                                 \
    static esp_err_t prefix##_open(const bus_cfg_t *cfg) {                     \
        return can_ops_open(port, cfg);                                        \
    }                                                                          \
    static esp_err_t prefix##_close(void) { return port_close(port); }         \
    static int prefix##_send(const bus_msg_t *msg, uint32_t flags) {           \
        return can_ops_send_controlled(port, msg, flags, NULL);                \
    }                                                                          \
    static int prefix##_send_controlled(const bus_msg_t *msg, uint32_t flags,  \
                                        bus_tx_control_t *control) {           \
        return can_ops_send_controlled(port, msg, flags, control);             \
    }                                                                          \
    static int prefix##_send_train(const bus_msg_t *msgs, unsigned count,      \
                                   bus_tx_control_t *control,                  \
                                   bus_tx_train_t *train) {                    \
        return can_ops_send_train(port, msgs, count, control, train);          \
    }                                                                          \
    static int prefix##_recv(bus_msg_t *msg, TickType_t wait) {                \
        return can_ops_recv(port, msg, wait);                                  \
    }                                                                          \
    static int prefix##_ioctl(bus_ioctl_t id, const void *in, void *out) {     \
        (void)in;                                                              \
        (void)out;                                                             \
        return can_ops_ioctl(port, id);                                        \
    }                                                                          \
    const bus_ops_t ops = {                                                    \
        .name = label,                                                         \
        .open = prefix##_open,                                                 \
        .close = prefix##_close,                                               \
        .send = prefix##_send,                                                 \
        .send_controlled = prefix##_send_controlled,                           \
        .send_train = prefix##_send_train,                                     \
        .recv = prefix##_recv,                                                 \
        .ioctl = prefix##_ioctl,                                               \
        .listener = &(port)->listener,                                         \
    }

CAN_PORT_OPS(can_bus_ops, can0, CAN0_PORT, "CAN");
#if OPENDIAG_HAS_CAN1_MCP251XFD
CAN_PORT_OPS(can1_bus_ops, can1, CAN1_PORT, "CAN1");
#endif
