/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The radio's task, and the stack's clock: radio.h. */
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "link.h"
#include "radio.h"

#define UNIT        125000000LL /* cycles */
#define UNIT_TICKS  36000504LL  /* 36000000 by this chip's clock; the network's runs 14 ppm faster (follow) */
#define SETTLE_US   125U
#define EARLY_RX    (1000LL * RADIO_CYCLES_US) /* an operation is taken so long before its start */
#define EARLY_TX    (2400LL * RADIO_CYCLES_US)

extern int32_t esp_sdr_fofs_khz;

struct radio_count radio_count = {.open_late_us = INT32_MIN, .loudest_dbm = INT32_MIN, .decoded_us = INT32_MIN, .spare_us = INT32_MAX};
TaskHandle_t radio_task, radio_reader;
volatile int radio_gain = 55; /* noise at -110 dBm; a gateway at -48 dBm is still read. 40: noise at -95 */

static int64_t offset; /* core 1's cycles less esp_timer's time: one crystal, so it stays */
static uint16_t channel_now;
bool radio_on_receive; /* tuned to channel_now for receiving, and nothing has changed it since */

uint64_t radio_ticks(int64_t cycles)
{
	return (uint64_t)(cycles / UNIT * UNIT_TICKS + cycles % UNIT * UNIT_TICKS / UNIT);
}

int64_t radio_cycles(uint64_t ticks)
{
	const int64_t t = (int64_t)ticks;

	return t / UNIT_TICKS * UNIT + t % UNIT_TICKS * UNIT / UNIT_TICKS;
}

int64_t radio_now_cycles(void) { return esp_timer_get_time() * RADIO_CYCLES_US + offset; }

uint32_t radio_channel_mhz(uint16_t channel)
{
	const uint32_t khz = 450144U + channel * 864U;

	esp_sdr_fofs_khz = (int32_t)(khz % 1000U);
	return khz / 1000U;
}

/* Both frequencies of a channel once the slow way, 8 ms; the driver keeps them (nomodem.patch: of all channels). */
static int learn(uint16_t channel)
{
	const uint32_t mhz = radio_channel_mhz(channel);

	esp_sdr_fastlock_set_settle(3000U);
	int ret = esp_sdr_set_freq(mhz);

	if (ret == 0) ret = esp_sdr_set_freq(mhz + 4U);
	esp_sdr_fastlock_set_settle(SETTLE_US);
	return ret;
}

static int learn_all(void)
{
	int ret = 0;

	esp_sdr_fastlock_reset();
	esp_sdr_fastlock_enable(1);
	for (uint16_t c = RADIO_CHANNEL_MIN; c <= RADIO_CHANNEL_MAX && ret == 0; c += 2U) ret = learn(c);
	channel_now = 0;
	radio_on_receive = false;
	return ret;
}

void radio_channel_is(uint16_t channel)
{
	channel_now = channel;
	radio_on_receive = true;
}

int radio_channel(uint16_t channel)
{
	if (channel == channel_now && radio_on_receive) return 0;
	const int ret = channel % 2U == 0U ? learn(channel) : esp_sdr_set_freq(radio_channel_mhz(channel) + 4U);

	channel_now = ret == 0 ? channel : 0U;
	radio_on_receive = ret == 0;
	return ret;
}

/* The last operations, for the command `trace`. */
#define TRACE 48U
static struct {
	uint8_t type, result, mode;
	uint16_t channel;
	int64_t start;                  /* cycles */
	int32_t taken, planned, ended;  /* us after start */
	uint32_t packets, bad, others;  /* counted until its end */
} trace[TRACE] EXT_RAM_BSS_ATTR;
static uint32_t traced;

static void trace_add(const struct radio_op *op, int64_t began, int ret)
{
	const int64_t start = radio_cycles(op->start);

	trace[traced % TRACE] = (__typeof__(trace[0])){
		.type = op->type, .result = (uint8_t)ret, .mode = op->type == RADIO_RX ? op->rx.mode : op->type == RADIO_TX ? op->tx.subslots : 0, .channel = op->channel, .start = start,
		.taken = (int32_t)((began - start) / RADIO_CYCLES_US), .planned = (int32_t)((radio_cycles(op->end) - start) / RADIO_CYCLES_US),
		.ended = (int32_t)(((int64_t)sdr_cycles64() - start) / RADIO_CYCLES_US),
		.packets = radio_count.packets, .bad = radio_count.bad, .others = radio_count.others};
	traced++;
}

void radio_trace(void)
{
	for (uint32_t i = traced > TRACE ? traced - TRACE : 0U; i < traced; i++) {
		const __typeof__(trace[0]) *t = &trace[i % TRACE];

		link_printf("%lld.%03d ms %s%u on %u: taken %ld, until %ld, ended %ld us: %s; packets %lu, wrong %lu, others %lu\n", (long long)(t->start / 240000), (int)(t->start / 240 % 1000),
			    t->type == RADIO_TX ? "send " : t->type == RADIO_RX ? "receive " : "measure ", t->mode, t->channel, (long)t->taken, (long)t->planned, (long)t->ended,
			    t->result == RADIO_LATER ? "read on" : onrp_phy_result_str(t->result), (unsigned long)t->packets, (unsigned long)t->bad, (unsigned long)t->others);
	}
}

static void run(void)
{
	static struct radio_op op;
	int gain = -1;

	for (;;) {
		if (!phy_next(&op, false)) {
			(void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
			continue;
		}
		const int64_t left = radio_cycles(op.start) - (int64_t)sdr_cycles64() - (op.type == RADIO_TX ? EARLY_TX : EARLY_RX);

		if (left > 1000LL * RADIO_CYCLES_US) {
			(void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(left / (1000 * RADIO_CYCLES_US)));
			continue;
		}
		if (!phy_next(&op, true)) continue;
		if (gain != radio_gain) {
			gain = radio_gain;
			(void)esp_sdr_rx_set_gain(gain);
		}
		const int64_t began = (int64_t)sdr_cycles64();
		const int ret = op.type == RADIO_TX ? (int)radio_tx(&op) : op.type == RADIO_RX ? radio_rx(&op) : (int)radio_rssi(&op);

		trace_add(&op, began, ret);
		if (ret != RADIO_LATER) phy_done(op.handle, (enum onrp_phy_result)ret);
		if (ret == ONRP_PHY_ERR_RADIO) (void)learn_all(); /* warmer or colder than when the settings were learned */
	}
}

static void task(void *arg)
{
	TaskHandle_t const starter = arg;
	int ret = esp_sdr_init();

	offset = (int64_t)sdr_cycles64() - esp_timer_get_time() * RADIO_CYCLES_US;
	if (ret == 0) ret = esp_sdr_tx_set_gain(RADIO_POWER_STEP);
	if (ret == 0) ret = learn_all();
	if (ret == 0) ret = radio_rx_init();
	xTaskNotify(starter, (uint32_t)ret, eSetValueWithOverwrite);
	if (ret == 0) run();
	vTaskSuspend(NULL);
}

int radio_start(void)
{
	uint32_t ret = 0;

	if (xTaskCreatePinnedToCore(task, "radio", 6144, xTaskGetCurrentTaskHandle(), SDR_TASK_PRIO_BASE, &radio_task, 1) != pdPASS) return -ENOMEM;
	(void)xTaskNotifyWait(0, UINT32_MAX, &ret, portMAX_DELAY);
	return (int)ret;
}
