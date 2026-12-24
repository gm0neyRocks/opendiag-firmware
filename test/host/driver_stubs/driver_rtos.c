/* SPDX-License-Identifier: GPL-3.0-only */
#include "driver_rtos.h"
#include <stdlib.h>
#include <string.h>
#include "fake_clock.h"
#include "td_test.h"

struct driver_queue {
    struct driver_queue *next;
    struct driver_queue *set;
    bool deleted, mutex;
    unsigned count, capacity, item_size;
    unsigned selected;
    void *data;
};
static struct driver_queue *objects;
/* A worker is told apart by the semaphore it gives on its way out, which its
 * creator made just before it. */
static struct driver_worker {
    TaskFunction_t fn;
    void *arg;
    bool alive;
    struct driver_queue *exit_sem;
} workers[DRIVER_WORKERS];
static struct driver_worker *running;
static struct driver_queue *last_binary;
int driver_max_workers = 1;
int driver_allocations, driver_live_objects, driver_fail_allocation;
int driver_queue_set_waits;
bool driver_fail_task, driver_exit_on_wait;
int driver_set_joins, driver_fail_set_join;
int driver_task_starts, driver_task_exits, driver_notifications;
uint32_t (*driver_notify_take_hook)(void);

static int workers_alive(void) {
    int n = 0;
    for (int i = 0; i < DRIVER_WORKERS; i++)
        n += workers[i].alive;
    return n;
}

/* The worker that gives @p sem, or with one alive, that one. */
static struct driver_worker *worker_for(struct driver_queue *sem) {
    struct driver_worker *only = NULL;
    for (int i = 0; i < DRIVER_WORKERS; i++) {
        if (!workers[i].alive)
            continue;
        if (sem && workers[i].exit_sem == sem)
            return &workers[i];
        only = &workers[i];
    }
    return workers_alive() == 1 ? only : NULL;
}

static void run_worker(struct driver_worker *w) {
    TEST_ASSERT_NOT_NULL(w);
    running = w;
    w->fn(w->arg);
    running = NULL;
    TEST_ASSERT_FALSE(w->alive);
}

void driver_rtos_reset(void) {
    driver_queue_set_waits = 0;
    TEST_ASSERT_EQUAL_INT(0, driver_live_objects);
    TEST_ASSERT_EQUAL_INT(0, workers_alive());
    while (objects) {
        struct driver_queue *next = objects->next;
        free(objects);
        objects = next;
    }
    driver_allocations = driver_fail_allocation = 0;
    driver_set_joins = driver_fail_set_join = 0;
    driver_task_starts = driver_task_exits = driver_notifications = 0;
    driver_fail_task = driver_exit_on_wait = false;
    driver_notify_take_hook = NULL;
    memset(workers, 0, sizeof(workers));
    last_binary = NULL;
    driver_max_workers = 1;
}

QueueHandle_t xQueueCreate(UBaseType_t count, UBaseType_t size) {
    driver_allocations++;
    if (driver_allocations == driver_fail_allocation)
        return NULL;
    struct driver_queue *q = calloc(1, sizeof(*q));
    TEST_ASSERT_NOT_NULL(q);
    q->capacity = count;
    q->item_size = size;
    q->data = calloc(count, size ? size : 1);
    TEST_ASSERT_NOT_NULL(q->data);
    q->next = objects;
    objects = q;
    driver_live_objects++;
    return q;
}
void vQueueDelete(QueueHandle_t q) {
    TEST_ASSERT_NOT_NULL(q);
    TEST_ASSERT_FALSE(q->deleted);
    q->deleted = true;
    free(q->data);
    q->data = NULL;
    driver_live_objects--;
}
UBaseType_t uxQueueMessagesWaitingFromISR(QueueHandle_t q) {
    TEST_ASSERT_FALSE(q->deleted);
    return q->count;
}
BaseType_t xQueueReset(QueueHandle_t q) {
    TEST_ASSERT_FALSE(q->deleted);
    q->count = 0;
    return pdPASS;
}
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait) {
    TEST_ASSERT_FALSE(q->deleted);
    if (q->count == q->capacity)
        return pdFALSE;
    if (q->item_size)
        memcpy((char *)q->data + q->count * q->item_size, item, q->item_size);
    q->count++;
    if (q->set) {
        TEST_ASSERT_TRUE(q->set->count < q->set->capacity);
        TEST_ASSERT_EQUAL_INT(pdTRUE, xQueueSend(q->set, &q, 0));
    }
    return pdTRUE;
}
BaseType_t xQueueSendFromISR(QueueHandle_t q, const void *item,
                             BaseType_t *woken) {
    return xQueueSend(q, item, 0);
}
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait) {
    TEST_ASSERT_FALSE(q->deleted);
    if (!q->count)
        return pdFALSE;
    if (q->set) {
        TEST_ASSERT_TRUE(q->selected > 0);
        q->selected--;
    }
    if (q->item_size) {
        memcpy(item, q->data, q->item_size);
        memmove(q->data, (char *)q->data + q->item_size,
                (q->count - 1) * q->item_size);
    }
    q->count--;
    return pdTRUE;
}
QueueSetHandle_t xQueueCreateSet(UBaseType_t n) {
    return xQueueCreate(n, sizeof(void *));
}
BaseType_t xQueueAddToSet(QueueSetMemberHandle_t q, QueueSetHandle_t set) {
    driver_set_joins++;
    if (driver_set_joins == driver_fail_set_join)
        return pdFAIL;
    TEST_ASSERT_NULL(q->set);
    TEST_ASSERT_EQUAL_INT(0, q->count);
    q->set = set;
    return pdPASS;
}
BaseType_t xQueueRemoveFromSet(QueueSetMemberHandle_t q, QueueSetHandle_t set) {
    TEST_ASSERT_TRUE(q->set == set);
    q->set = NULL;
    return pdPASS;
}
QueueSetMemberHandle_t xQueueSelectFromSet(QueueSetHandle_t set,
                                           TickType_t wait) {
    if (wait)
        driver_queue_set_waits++;
    QueueHandle_t member = NULL;
    if (xQueueReceive(set, &member, 0) == pdTRUE)
        member->selected++;
    return member;
}
SemaphoreHandle_t xSemaphoreCreateMutex(void) {
    struct driver_queue *q = xQueueCreate(1, 0);
    if (q) {
        q->mutex = true;
        q->count = 1;
    }
    return q;
}
SemaphoreHandle_t xSemaphoreCreateBinary(void) {
    last_binary = xQueueCreate(1, 0);
    return last_binary;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t sem) {
    return xQueueSend(sem, NULL, 0);
}
BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t sem, BaseType_t *woken) {
    return xSemaphoreGive(sem);
}
BaseType_t xSemaphoreTake(SemaphoreHandle_t sem, TickType_t wait) {
    struct driver_queue *q = sem;
    TEST_ASSERT_NOT_NULL(q);
    TEST_ASSERT_FALSE(q->deleted);
    if (!q->count && wait && driver_exit_on_wait && !q->mutex &&
        worker_for(q)) {
        run_worker(worker_for(q));
    }
    if (!q->count && wait) {
        TEST_ASSERT_FALSE(q->mutex);
        TEST_ASSERT_TRUE(wait != portMAX_DELAY);
        fake_clock_advance_ms(wait);
    }
    return xQueueReceive(q, NULL, 0);
}
void vSemaphoreDelete(SemaphoreHandle_t sem) { vQueueDelete(sem); }
BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack,
                       void *arg, UBaseType_t priority, TaskHandle_t *created) {
    if (driver_fail_task)
        return pdFAIL;
    TEST_ASSERT_TRUE(workers_alive() < driver_max_workers);
    struct driver_worker *w = workers[0].alive ? &workers[1] : &workers[0];
    *w = (struct driver_worker){fn, arg, true, last_binary};
    *created = w;
    driver_task_starts++;
    return pdPASS;
}
void driver_run_worker(void) { run_worker(worker_for(NULL)); }
void vTaskDelete(TaskHandle_t task) {
    TEST_ASSERT_NULL(task); /* Never force-delete a live worker. */
    TEST_ASSERT_NOT_NULL(running);
    TEST_ASSERT_TRUE(running->alive);
    running->alive = false;
    driver_task_exits++;
}
void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken) {
    TEST_ASSERT_TRUE(workers_alive() > 0);
    TEST_ASSERT_NOT_NULL(task);
    driver_notifications++;
}
/* Named ulTaskNotifyTake here; freertos/task.h renames it to driver_task_take
 * for every suite that links this file, so it does not clash with the
 * idf_stub.c version that the other suites use. */
uint32_t ulTaskNotifyTake(BaseType_t clear_on_exit, TickType_t ticks_to_wait) {
    (void)clear_on_exit;
    if (driver_notify_take_hook)
        return driver_notify_take_hook();
    fake_clock_advance_ms((uint32_t)ticks_to_wait);
    return 0;
}
