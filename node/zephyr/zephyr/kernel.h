/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
/* The part of Zephyr's kernel that OpenNR+'s node uses, on FreeRTOS. Everything static is made at its first use;
 * the threads start with shim_start(). */
#include <errno.h>
#include <stdbool.h>
#include <string.h>

#include "esp_cpu.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

typedef struct { int64_t us; } k_timeout_t; /* below 0: for ever */
#define K_FOREVER ((k_timeout_t){-1})
#define K_NO_WAIT ((k_timeout_t){0})
#define K_USEC(n) ((k_timeout_t){(int64_t)(n)})
#define K_MSEC(n) ((k_timeout_t){(int64_t)(n) * 1000})
#define K_SECONDS(n) ((k_timeout_t){(int64_t)(n) * 1000000})

/* CONFIG_SYS_CLOCK_TICKS_PER_SEC is 1000000: a tick is a microsecond of esp_timer. */
static inline int64_t k_uptime_ticks(void) { return esp_timer_get_time(); }
static inline int64_t k_uptime_get(void) { return esp_timer_get_time() / 1000; }
static inline int64_t k_uptime_seconds(void) { return esp_timer_get_time() / 1000000; }
static inline uint32_t k_cycle_get_32(void) { return esp_cpu_get_cycle_count(); }
#define k_ms_to_ticks_ceil64(ms) ((int64_t)(ms) * 1000)
#define k_ticks_to_ms_ceil64(t) (((int64_t)(t) + 999) / 1000)
void k_sleep(k_timeout_t t);

/* Locks */
struct k_mutex { SemaphoreHandle_t h; StaticSemaphore_t mem; };
#define K_MUTEX_DEFINE(name) struct k_mutex name
int k_mutex_init(struct k_mutex *m);
int k_mutex_lock(struct k_mutex *m, k_timeout_t t);
int k_mutex_unlock(struct k_mutex *m);

struct k_sem { SemaphoreHandle_t h; StaticSemaphore_t mem; unsigned int initial, limit; };
#define K_SEM_DEFINE(name, i, l) struct k_sem name = {.initial = (i), .limit = (l)}
int k_sem_take(struct k_sem *s, k_timeout_t t);
void k_sem_give(struct k_sem *s);

struct k_spinlock { portMUX_TYPE mux; bool ready; };
typedef int k_spinlock_key_t;
k_spinlock_key_t k_spin_lock(struct k_spinlock *l);
void k_spin_unlock(struct k_spinlock *l, k_spinlock_key_t key);
#define K_SPINLOCK(l) for (k_spinlock_key_t shim_k = k_spin_lock(l), shim_i = 0; shim_i == 0; k_spin_unlock(l, shim_k), shim_i = 1)
unsigned int irq_lock(void);
void irq_unlock(unsigned int key);

/* Queues */
struct k_msgq { QueueHandle_t h; StaticQueue_t mem; uint8_t *buf; size_t size; uint32_t max; };
#define K_MSGQ_DEFINE(name, sz, n, align)                                                          \
	static uint8_t name##_mem[(sz) * (n)] __aligned(4);                                        \
	struct k_msgq name = {.buf = name##_mem, .size = (sz), .max = (n)}
int k_msgq_put(struct k_msgq *q, const void *d, k_timeout_t t);
int k_msgq_get(struct k_msgq *q, void *d, k_timeout_t t);
uint32_t k_msgq_num_free_get(struct k_msgq *q);

/* Threads. Zephyr's stack sizes are for Arm: here half as much again and 2 kB. */
struct shim_thread {
	const char *name;
	void (*fn)(void *, void *, void *);
	void *a, *b, *c;
	uint32_t stack;
	int prio;
	TaskHandle_t h;
	struct shim_thread *next;
};
typedef struct shim_thread *k_tid_t;
#define K_PRIO_PREEMPT(n) (n)
void shim_thread_add(struct shim_thread *t);
/* FreeRTOS' priority for Zephyr's: below the radio's own tasks. */
int shim_prio(int prio);
#define SHIM_STACK(n) ((n) * 3U / 2U + 2048U)
#define K_THREAD_DEFINE(tid, st, entry, p1, p2, p3, pr, opt, delay)                                \
	static struct shim_thread tid##_t = {.name = #tid, .fn = (entry), .a = (p1), .b = (p2), .c = (p3), .stack = (st), .prio = (pr)}; \
	static const k_tid_t tid __unused = &tid##_t;                                              \
	static void __attribute__((constructor)) tid##_add(void) { shim_thread_add(&tid##_t); }
int k_thread_stack_space_get(k_tid_t t, size_t *unused);
#define K_THREAD_STACK_DEFINE(name, n) enum { name##_size = (n) }; static uint8_t name[4]
#define K_THREAD_STACK_SIZEOF(name) name##_size

/* Work */
struct k_work { void (*fn)(struct k_work *w); };
struct k_work_q;
struct k_work_delayable { struct k_work work; int64_t due; bool pending; struct k_work_q *q; struct k_work_delayable *next; };
struct k_work_q { portMUX_TYPE mux; TaskHandle_t h; struct k_work_delayable *first; bool ready; };
struct k_work_queue_config { const char *name; };
extern struct k_work_q k_sys_work_q;
#define K_WORK_DELAYABLE_DEFINE(name, f) struct k_work_delayable name = {.work = {.fn = (f)}}
void k_work_init_delayable(struct k_work_delayable *d, void (*fn)(struct k_work *w));
void k_work_queue_init(struct k_work_q *q);
void k_work_queue_start(struct k_work_q *q, void *stack, size_t size, int prio, const struct k_work_queue_config *c);
int k_work_reschedule_for_queue(struct k_work_q *q, struct k_work_delayable *d, k_timeout_t t);
int k_work_reschedule(struct k_work_delayable *d, k_timeout_t t);
int k_work_cancel_delayable(struct k_work_delayable *d);
bool k_work_delayable_is_pending(const struct k_work_delayable *d);
int64_t k_work_delayable_remaining_get(const struct k_work_delayable *d);
static inline struct k_work_delayable *k_work_delayable_from_work(struct k_work *w) { return CONTAINER_OF(w, struct k_work_delayable, work); }

/* Timers: the function runs in esp_timer's task. */
struct k_timer { void (*fn)(struct k_timer *t); esp_timer_handle_t h; };
#define K_TIMER_DEFINE(name, f, stop) struct k_timer name = {.fn = (f)}
void k_timer_start(struct k_timer *t, k_timeout_t first, k_timeout_t period);
void k_timer_stop(struct k_timer *t);

/* All threads and the system work queue. */
void shim_start(void);
