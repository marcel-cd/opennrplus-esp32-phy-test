/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* uplink: a child's part against a Nordic board in `pp ft`: follows its beacons, sends in the planned slots, reads the timing
 * error from the answers. Only the beacons steer the time, not the answers: so those are a measurement. */
#include <errno.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "link.h"
#include "listen.h"
#include "sdr_os.h"
#include "send.h"
#include "take.h"

#define EARLY     36000LL   /* cycles: 150 us */
#define ANSWER    1200000LL /* 5 ms from start to start */
#define SETTLED   4U        /* beacons before the first packet */
#define LOST      8U
#define SETTLE_US 125U

static uint32_t le32(const uint8_t *b) { return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24; }

static bool beacon(const struct taken *t)
{
	return t->p.header_len == 10U && (t->len == 0 || (t->len >= 16 && t->data[0] == 0xD1 && t->data[1] == 3U));
}

static bool answer(const struct taken *t)
{
	return t->p.header_len == 10U && t->p.header[5] == SEND_ID >> 8 && t->p.header[6] == (SEND_ID & 0xffU) &&
	       (t->len == 0 || (t->len >= 18 && t->data[0] == 0xD1 && t->data[1] == 5U));
}

/* One packet in slot `slot`, at cycle `start`. 0, or what send_prepare and send_at return. */
static int one(uint32_t channel, uint32_t mcs, uint32_t number, uint32_t slot, int64_t start, long long beacon_error, uint32_t *answers)
{
	static struct taken t;
	const uint8_t message[14] = {0xD1, 4, (uint8_t)number, 0, sizeof(message), 0, 0, 0, 0, 0,
				     (uint8_t)slot, (uint8_t)(slot >> 8), (uint8_t)(slot >> 16), (uint8_t)(slot >> 24)};
	struct send_result r = {0};
	int ret = send_prepare(channel, false, mcs, message, sizeof(message), &r);
	const int32_t spare_us = (int32_t)((start - (int64_t)sdr_cycles64()) / 240);

	if (ret == 0) {
		clock_sleep(start);
		ret = send_at(channel, start, &r);
	}
	if (ret != 0) return ret;
	const char *miss = take(start + ANSWER - EARLY, TAKE_SHORT, SEND_NET, answer, &t);

	if (miss != NULL || le32(&t.data[10]) != slot) {
		link_printf("uplink %lu: no answer (%s)\n", (unsigned long)number, miss != NULL ? miss : "another slot");
		return 0;
	}
	++*answers;
	link_printf("uplink %lu: %ld ticks late, beacon error %lld, answer %lld, SNR there %d, ready %ld us before\n",
		    (unsigned long)number, (long)(int32_t)le32(&t.data[14]), beacon_error, (long long)(t.at - start - ANSWER),
		    (int)(int16_t)(t.data[8] | t.data[9] << 8), (long)spare_us);
	return 0;
}

static int run(uint32_t channel, uint32_t count, uint32_t mcs, int32_t earlier_ns)
{
	static struct taken t;
	struct clock c;
	uint32_t sent = 0, answers = 0, missed = 0, busy = 0;
	int ret = listen_tune(channel);

	if (ret != 0) return ret;
	for (uint32_t i = 0; take(0, TAKE_LONG, SEND_NET, beacon, &t) != NULL; i++) {
		if (i % 64U == 0U) sdr_sleep_ms(1); /* the idle task of this core */
		if (i == 2000U || link_pending()) return -ETIMEDOUT;
	}
	uint32_t slot = le32(&t.data[10]);
	const uint32_t period_ms = t.data[14] | (uint32_t)t.data[15] << 8;

	if (period_ms < 200U || period_ms % 10U != 0U) return -EINVAL;
	link_printf("beacons every %lu ms\n", (unsigned long)period_ms);
	clock_start(&c, t.at, period_ms * 240000LL);
	while (ret == 0 && sent < count && c.row < LOST && !link_pending()) {
		clock_sleep(c.next - EARLY);
		const char *miss = take(c.next - EARLY, TAKE_SHORT, SEND_NET, beacon, &t);
		long long error = 0;

		slot += period_ms * 24U / 10U;
		if (miss != NULL) {
			missed++;
			clock_missed(&c);
		} else {
			error = clock_heard(&c, t.at);
		}
		if (c.heard < SETTLED) continue;
		/* c.next is the next beacon now: half a period back. */
		ret = one(channel, mcs, sent, slot + period_ms * 12U / 10U, c.next - clock_here(&c, c.period / 2) - earlier_ns * 6LL / 25, error, &answers);
		if (ret == -EBUSY && ++busy < 5U) {
			ret = 0;
			continue;
		}
		if (ret == 0) sent++;
	}
	link_printf("%lu sent, %lu answers; %lu beacons, %lu missed; %lu times busy; clocks %ld ppb apart\n", (unsigned long)sent,
		    (unsigned long)answers, (unsigned long)c.heard, (unsigned long)missed, (unsigned long)busy, (long)c.ppb);
	return ret;
}

int uplink_run(uint32_t channel, uint32_t count, uint32_t mcs, uint32_t power_step, int32_t earlier_ns)
{
	if (!send_allowed(channel, count, mcs, power_step) || earlier_ns < -50000 || earlier_ns > 50000) return -EINVAL;
	if (listen_memory() == NULL) return -ENOMEM;
	int ret = send_fast(channel, SETTLE_US);

	if (ret == 0) ret = esp_sdr_tx_set_gain((int)power_step);
	if (ret == 0) ret = run(channel, count, mcs, earlier_ns);
	listen_untune();
	esp_sdr_fastlock_reset();
	(void)esp_sdr_tx_set_gain(0);
	return ret;
}
