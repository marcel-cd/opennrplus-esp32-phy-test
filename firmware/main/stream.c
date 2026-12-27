/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * The dump engine writes a ring of 16384 words into one of three banks; a bank can be read only
 * after the engine has left it. The place in the ring goes on over a switch of banks: a bank
 * that is written up to place e means the next one starts at e. As esp_sdr_rx_span.c does, marks
 * in both banks around the planned place of a switch show where it was, and that nothing is missing.
 */
#include <errno.h>
#include <string.h>

#include "esp_sdr_priv.h"
#include "stream.h"

#define WRITE_INDEX_REG 0x60033d60U
#define PLACES 16384U
#define MASK   (PLACES - 1U)
#define UNIT   STREAM_UNIT
#define LEAD   16U
#define LATE   1024U /* a switch may come nearly so many words (64 us) after its place */
#define BANKS  3U

static uint32_t *const banks[BANKS] = {__esp_sdr_bank_start, __esp_sdr_bank1_start, __esp_sdr_bank0_start};
static const uint8_t bank_bit[BANKS] = {2, 1, 0};

static ALWAYS_INLINE uint32_t place(void) { return REG_READ(WRITE_INDEX_REG) & MASK; }

static void mark(uint32_t *bank, uint32_t at)
{
	/* at is a multiple of 16: no 16 words go over the ring's end. */
	for (uint32_t j = 0; j < LEAD + LATE; j += 16U) {
		uint32_t *to = &bank[(at - LEAD + j) & MASK];

		to[0] = to[1] = to[2] = to[3] = to[4] = to[5] = to[6] = to[7] = SENTINEL;
		to[8] = to[9] = to[10] = to[11] = to[12] = to[13] = to[14] = to[15] = SENTINEL;
	}
}

/* The whole bank, 16 octets at a time: about 20 us. Before the radio has it: then nothing can be written there. */
static void mark_all(uint32_t *bank)
{
	const uint32_t value = SENTINEL;
	const uint32_t *v = &value;
	uint32_t n = PLACES / 4U;

	__asm__ volatile("ee.vldbc.32 q0, %1\n\t"
			 "loopgtz %2, 1f\n\t"
			 "ee.vst.128.ip q0, %0, 16\n"
			 "1:\n"
			 : "+a"(bank) : "a"(v), "a"(n) : "memory");
}

static ALWAYS_INLINE void use_bank(uint32_t saved, uint32_t k)
{
	DUMP_USAGE_WRITE((saved & ~DUMP_USAGE_M) | (BIT(bank_bit[k % BANKS]) << DUMP_USAGE_S));
}

/* From the marks around `at` on: the first place that is one (marked) or is none; LATE: not there. */
static uint32_t edge(const uint32_t *bank, uint32_t at, bool marked)
{
	uint32_t j = 0;

	while (j < LATE && (bank[(at + j) & MASK] == SENTINEL) != marked) j++;
	return j;
}

static int broken(struct stream_stats *stats, uint32_t why)
{
	stats->why = why;
	stats->when = stats->units;
	return -EIO;
}

/* Until a break: 0 when more() ended it, else -EIO. */
static int run(const struct stream_user *user, struct stream_stats *stats, uint32_t saved, uint32_t *waited)
{
	const uint32_t ctrl = DUMP_CTRL_CIRCULAR | DUMP_CTRL_16MSPS;
	uint32_t at, from, late_before = 0;

	mark_all(banks[0]);
	const unsigned int key = sdr_irq_mask();

	REG_WRITE(DUMP_CTRL_REG, 0);
	REG_WRITE(DUMP_CONFIG_REG, DUMP_CONFIG_IQ);
	REG_WRITE(DUMP_CTRL_REG, ctrl);
	use_bank(saved, 0);
	REG_WRITE(DUMP_CTRL_REG, ctrl | DUMP_CTRL_RUN);
	const uint32_t now = sdr_cycles32();
	const uint32_t first = place();

	sdr_irq_restore(key);
	/* 16: the filter's vectors; places go on over the banks, so every unit is as well aligned */
	from = (first + 2U * LEAD) & MASK & ~15U;
	at = from;
	user->begin(now + ((from - first) & MASK) * 15U);
	mark(banks[1], at + UNIT);
	mark(banks[1], at + 2U * UNIT);
	for (uint32_t k = 0;; k++) {
		uint32_t t = sdr_cycles32(), late, stop = 0;
		const uint32_t start = t, *bank = banks[k % BANKS];

		at = (at + UNIT) & MASK; /* where the next bank starts */
		/* No interrupt between the place and the switch; the wait is shorter than one unit. */
		const unsigned int locked = sdr_irq_mask();

		do {
			stop = user->stop != NULL ? *user->stop : 0U;
			if (stop != 0U && (int32_t)(sdr_cycles32() - stop) >= 0) break;
			stop = 0U;
			late = (place() - at) & MASK;
		} while (late >= PLACES / 2U && sdr_cycles32() - start < 240U * 2000U);
		if (stop != 0U) {
			const uint32_t last = (place() - 4U) & MASK, count = (last - from) & MASK, one = MIN(count, PLACES - from);

			esp_sdr_dump_disarm(saved);
			sdr_irq_restore(locked);
			if (count > 2U * UNIT) return 0; /* the last switch was after it: nothing new */
			user->words(bank + from, one);
			if (count != one) user->words(bank, count - one);
			return 0;
		}
		use_bank(saved, k + 1U);
		sdr_irq_restore(locked);
		*waited += sdr_cycles32() - t;
		if (late >= PLACES / 2U) return broken(stats, 1U);
		if (late > LATE - 64U) return broken(stats, 2U);
		mark(banks[(k + 2U) % BANKS], at + UNIT);
		mark(banks[(k + 2U) % BANKS], at + 2U * UNIT);

		/* This bank starts where the last one ended, and ends within the marks. */
		if (k != 0U && (edge(bank, at - UNIT, false) != late_before || bank[(at - UNIT - 1U) & MASK] != SENTINEL)) {
			return broken(stats, 3U);
		}
		late = edge(bank, at, true);
		if (late == LATE) return broken(stats, 4U);
		late_before = late;
		stats->late = MAX(stats->late, late);
		stats->units++;
		const uint32_t end = (at + late) & MASK, count = (end - from) & MASK, one = MIN(count, PLACES - from);

		user->words(bank + from, one);
		if (count != one) user->words(bank, count - one);
		from = end;
		if (!user->more()) return 0;
	}
}

int stream_run(const struct stream_user *user, struct stream_stats *stats)
{
	uint64_t waited = 0;
	uint32_t units, bad = 0;
	int ret;

	memset(stats, 0, sizeof(*stats));
	sdr_mutex_lock(&esp_sdr_lock);
	(void)esp_sdr_rx_gain_refresh();
	const uint32_t saved = DUMP_USAGE_READ();
	const int64_t began = esp_timer_get_time();

	do {
		uint32_t w = 0;

		units = stats->units;
		ret = run(user, stats, saved, &w);
		waited += sdr_cycles_to_us(w);
		esp_sdr_dump_disarm(saved);
		if (ret != 0) {
			stats->breaks++;
			bad = stats->units - units > 10U ? 0U : bad + 1U;
		}
	} while (ret != 0 && bad < 10U);
	const uint64_t whole = (uint64_t)(esp_timer_get_time() - began);

	sdr_mutex_unlock(&esp_sdr_lock);
	stats->busy = whole == 0U ? 0U : (uint32_t)(1000U - MIN(waited * 1000U / whole, 1000U));
	return ret;
}
