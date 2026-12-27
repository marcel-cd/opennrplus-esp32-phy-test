/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* Zephyr's kernel calls on FreeRTOS: zephyr/kernel.h. */
#include <stdio.h>

#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "freertos/idf_additions.h"

#include <zephyr/drivers/hwinfo.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

static portMUX_TYPE making = portMUX_INITIALIZER_UNLOCKED, irq_mux = portMUX_INITIALIZER_UNLOCKED;
static struct shim_thread *threads;
struct k_work_q k_sys_work_q;

static TickType_t ticks(k_timeout_t t) { return t.us < 0 ? portMAX_DELAY : pdMS_TO_TICKS((t.us + 999) / 1000); }

void k_sleep(k_timeout_t t) { vTaskDelay(ticks(t)); }

int k_mutex_init(struct k_mutex *m)
{
	portENTER_CRITICAL(&making);
	if (m->h == NULL) m->h = xSemaphoreCreateRecursiveMutexStatic(&m->mem);
	portEXIT_CRITICAL(&making);
	return 0;
}

int k_mutex_lock(struct k_mutex *m, k_timeout_t t)
{
	if (m->h == NULL) (void)k_mutex_init(m);
	return xSemaphoreTakeRecursive(m->h, ticks(t)) == pdTRUE ? 0 : -EAGAIN;
}

int k_mutex_unlock(struct k_mutex *m) { return xSemaphoreGiveRecursive(m->h) == pdTRUE ? 0 : -EPERM; }

static void sem_make(struct k_sem *s)
{
	portENTER_CRITICAL(&making);
	if (s->h == NULL) s->h = xSemaphoreCreateCountingStatic(s->limit, s->initial, &s->mem);
	portEXIT_CRITICAL(&making);
}

int k_sem_take(struct k_sem *s, k_timeout_t t)
{
	if (s->h == NULL) sem_make(s);
	return xSemaphoreTake(s->h, ticks(t)) == pdTRUE ? 0 : -EAGAIN;
}

void k_sem_give(struct k_sem *s)
{
	if (s->h == NULL) sem_make(s);
	(void)xSemaphoreGive(s->h);
}

k_spinlock_key_t k_spin_lock(struct k_spinlock *l)
{
	if (!l->ready) {
		portENTER_CRITICAL(&making);
		if (!l->ready) portMUX_INITIALIZE(&l->mux);
		l->ready = true;
		portEXIT_CRITICAL(&making);
	}
	portENTER_CRITICAL(&l->mux);
	return 0;
}

void k_spin_unlock(struct k_spinlock *l, k_spinlock_key_t key)
{
	(void)key;
	portEXIT_CRITICAL(&l->mux);
}

unsigned int irq_lock(void)
{
	portENTER_CRITICAL(&irq_mux);
	return 0;
}

void irq_unlock(unsigned int key)
{
	(void)key;
	portEXIT_CRITICAL(&irq_mux);
}

static void msgq_make(struct k_msgq *q)
{
	portENTER_CRITICAL(&making);
	if (q->h == NULL) q->h = xQueueCreateStatic(q->max, q->size, q->buf, &q->mem);
	portEXIT_CRITICAL(&making);
}

int k_msgq_put(struct k_msgq *q, const void *d, k_timeout_t t)
{
	if (q->h == NULL) msgq_make(q);
	return xQueueSend(q->h, d, ticks(t)) == pdTRUE ? 0 : -EAGAIN;
}

int k_msgq_get(struct k_msgq *q, void *d, k_timeout_t t)
{
	if (q->h == NULL) msgq_make(q);
	return xQueueReceive(q->h, d, ticks(t)) == pdTRUE ? 0 : -EAGAIN;
}

uint32_t k_msgq_num_free_get(struct k_msgq *q)
{
	if (q->h == NULL) msgq_make(q);
	return uxQueueSpacesAvailable(q->h);
}

/* Threads: on core 0, their stacks in the external memory (the image runs from there too, so writing to the
 * flash does not switch the cache off). */
int shim_prio(int prio) { return prio < 0 ? 13 : MAX(1, 11 - prio); }

static TaskHandle_t start(const char *name, TaskFunction_t fn, void *arg, uint32_t stack, int prio)
{
	TaskHandle_t h = NULL;

	if (xTaskCreatePinnedToCoreWithCaps(fn, name, SHIM_STACK(stack), arg, (UBaseType_t)shim_prio(prio), &h, 0,
					    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
		printf("no memory for the task %s\n", name);
	}
	return h;
}

void shim_thread_add(struct shim_thread *t)
{
	t->next = threads;
	threads = t;
}

static void thread_main(void *arg)
{
	const struct shim_thread *t = arg;

	t->fn(t->a, t->b, t->c);
	vTaskSuspend(NULL);
}

int k_thread_stack_space_get(k_tid_t t, size_t *unused)
{
	*unused = t->h != NULL ? uxTaskGetStackHighWaterMark(t->h) : 0U;
	return 0;
}

void shim_start(void)
{
	k_work_queue_init(&k_sys_work_q);
	k_work_queue_start(&k_sys_work_q, NULL, 2048, -1, &(struct k_work_queue_config){"sys_work"});
	for (struct shim_thread *t = threads; t != NULL; t = t->next) t->h = start(t->name, thread_main, t, t->stack, t->prio);
}

/* Work: one task a queue, its items in a list; the earliest one due decides how long it waits. */
static void work_main(void *arg)
{
	struct k_work_q *q = arg;

	for (;;) {
		struct k_work_delayable *due = NULL;
		int64_t next = INT64_MAX;

		portENTER_CRITICAL(&q->mux);
		const int64_t now = esp_timer_get_time();

		for (struct k_work_delayable *d = q->first; d != NULL; d = d->next) {
			if (d->pending && d->due < next) {
				next = d->due;
				due = d;
			}
		}
		if (due != NULL && next <= now) due->pending = false;
		else due = NULL;
		portEXIT_CRITICAL(&q->mux);
		if (due != NULL) {
			due->work.fn(&due->work);
			continue;
		}
		/* A FreeRTOS tick is 1 ms: wakes up to 1 ms late, within the MAC's margin of 2 ms. */
		(void)ulTaskNotifyTake(pdTRUE, next == INT64_MAX ? portMAX_DELAY : (TickType_t)MIN((next - now + 999) / 1000, 60000));
	}
}

void k_work_init_delayable(struct k_work_delayable *d, void (*fn)(struct k_work *w))
{
	*d = (struct k_work_delayable){.work = {.fn = fn}};
}

void k_work_queue_init(struct k_work_q *q)
{
	*q = (struct k_work_q){0};
	portMUX_INITIALIZE(&q->mux);
}

void k_work_queue_start(struct k_work_q *q, void *stack, size_t size, int prio, const struct k_work_queue_config *c)
{
	(void)stack;
	q->h = start(c->name, work_main, q, size, prio);
}

int k_work_reschedule_for_queue(struct k_work_q *q, struct k_work_delayable *d, k_timeout_t t)
{
	portENTER_CRITICAL(&q->mux);
	if (d->q == NULL) { /* once: an item stays with its queue */
		d->q = q;
		d->next = q->first;
		q->first = d;
	}
	d->due = esp_timer_get_time() + MAX(t.us, 0);
	d->pending = true;
	portEXIT_CRITICAL(&q->mux);
	if (q->h != NULL) xTaskNotifyGive(q->h);
	return 1;
}

int k_work_reschedule(struct k_work_delayable *d, k_timeout_t t) { return k_work_reschedule_for_queue(&k_sys_work_q, d, t); }

int k_work_cancel_delayable(struct k_work_delayable *d)
{
	d->pending = false;
	return 0;
}

bool k_work_delayable_is_pending(const struct k_work_delayable *d) { return d->pending; }

int64_t k_work_delayable_remaining_get(const struct k_work_delayable *d)
{
	return d->pending ? MAX(d->due - esp_timer_get_time(), 0) : 0;
}

static void timer_fn(void *arg)
{
	struct k_timer *t = arg;

	t->fn(t);
}

void k_timer_start(struct k_timer *t, k_timeout_t first, k_timeout_t period)
{
	const esp_timer_create_args_t a = {.callback = timer_fn, .arg = t, .name = "k_timer"};

	if (t->h == NULL && esp_timer_create(&a, &t->h) != ESP_OK) return;
	(void)esp_timer_stop(t->h);
	if (first.us == 0) t->fn(t);
	(void)esp_timer_start_periodic(t->h, (uint64_t)period.us);
}

void k_timer_stop(struct k_timer *t)
{
	if (t->h != NULL) (void)esp_timer_stop(t->h);
}

uint32_t ring_buf_space_get(struct ring_buf *r) { return r->size - (r->put - r->got); }

uint32_t ring_buf_put(struct ring_buf *r, const uint8_t *d, uint32_t n)
{
	n = MIN(n, ring_buf_space_get(r));
	for (uint32_t i = 0; i < n; i++) r->buf[(r->put + i) % r->size] = d[i];
	__atomic_store_n(&r->put, r->put + n, __ATOMIC_RELEASE);
	return n;
}

uint32_t ring_buf_get(struct ring_buf *r, uint8_t *d, uint32_t n)
{
	n = MIN(n, __atomic_load_n(&r->put, __ATOMIC_ACQUIRE) - r->got);
	for (uint32_t i = 0; i < n; i++) d[i] = r->buf[(r->got + i) % r->size];
	__atomic_store_n(&r->got, r->got + n, __ATOMIC_RELEASE);
	return n;
}

ssize_t hwinfo_get_device_id(uint8_t *to, size_t n)
{
	uint8_t mac[6];

	if (esp_efuse_mac_get_default(mac) != ESP_OK) return -EIO;
	n = MIN(n, sizeof(mac));
	memcpy(to, mac, n);
	return (ssize_t)n;
}

int hwinfo_get_reset_cause(uint32_t *cause)
{
	switch (esp_reset_reason()) {
	case ESP_RST_POWERON: *cause = RESET_POR; break;
	case ESP_RST_EXT: *cause = RESET_PIN; break;
	case ESP_RST_SW: *cause = RESET_SOFTWARE; break;
	case ESP_RST_BROWNOUT: *cause = RESET_BROWNOUT; break;
	case ESP_RST_PANIC: *cause = RESET_CPU_LOCKUP; break;
	case ESP_RST_INT_WDT:
	case ESP_RST_TASK_WDT:
	case ESP_RST_WDT: *cause = RESET_WATCHDOG; break;
	default: *cause = 0; break;
	}
	return 0;
}
