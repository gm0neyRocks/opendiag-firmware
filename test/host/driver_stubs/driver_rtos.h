/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
extern int driver_allocations, driver_live_objects, driver_fail_allocation;
extern int driver_set_joins, driver_fail_set_join;
extern bool driver_fail_task, driver_exit_on_wait;
extern int driver_task_starts, driver_task_exits, driver_notifications;
void driver_rtos_reset(void);
void driver_run_worker(void);

extern int driver_queue_set_waits;

/* Workers that may be alive at once: 1 unless a suite drives two ports. Back to
 * 1 on driver_rtos_reset(). */
#define DRIVER_WORKERS 2
extern int driver_max_workers;

/* Optional script for ulTaskNotifyTake(). When set, the stub returns whatever
 * the hook returns; it may also change test state. When NULL (the default,
 * restored by driver_rtos_reset()) the stub returns 0 after advancing the
 * fake clock by the wait, as a timed-out wait would. */
extern uint32_t (*driver_notify_take_hook)(void);
