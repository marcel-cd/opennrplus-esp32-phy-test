/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* A channel's level in every subslot (RSSI-1, TS 103 636-4 5.1.2): radio.h. */
#include <math.h>
#include <string.h>

#include "radio.h"
#include "stream.h"

#define SUBSLOT    360 /* samples */
#define OPEN_EARLY (300LL * RADIO_CYCLES_US)

static const struct radio_op *op;
static int64_t at;       /* the next sample's place, from the measurement's start on */
static uint64_t sum;     /* of one subslot */
static uint32_t n;
static int64_t where;    /* that subslot */
static uint32_t frame;   /* subslots a report */
static struct onrp_phy_evt e EXT_RAM_BSS_ATTR;

static void report(int64_t first)
{
	e.type = ONRP_PHY_EVT_RSSI;
	e.handle = op->handle;
	e.rssi.start_time = op->start + (uint64_t)first * ONRP_PHY_SUBSLOT_TICKS;
	e.rssi.carrier = op->channel;
	phy_event(&e);
	memset(e.rssi.subslot, ONRP_PHY_RSSI_NOT_MEASURED, sizeof(e.rssi.subslot));
	e.rssi.n = 0;
}

struct radio_raw radio_raw EXT_RAM_BSS_ATTR; /* of the report being made */
static uint32_t raw_sum, raw_n, raw_peak;

/* All 16 MHz, before the channel's filter: every 16th word, q and i of 10 bits. */
static void raw(const uint32_t *w, uint32_t count)
{
	for (uint32_t i = 0; i < count; i += 16U) {
		const int32_t q = (int32_t)(w[i] << 22) >> 22, p = (int32_t)(w[i] << 12) >> 22;
		const uint32_t m = (uint32_t)MAX(MAX(q, -q), MAX(p, -p));

		raw_sum += (uint32_t)(q * q + p * p);
		raw_n++;
		raw_peak = MAX(raw_peak, m);
	}
}

static uint64_t power(const struct nr_ci *x, size_t count)
{
	uint64_t s = 0;

	for (; count >= 4U; count -= 4U, x += 4) {
		uint32_t four = 0;

		for (unsigned int k = 0; k < 4U; k++) four += ((uint32_t)((int32_t)x[k].re * x[k].re) + (uint32_t)((int32_t)x[k].im * x[k].im)) >> 2;
		s += (uint64_t)four << 2;
	}
	for (; count != 0U; count--, x++) s += (uint32_t)((int32_t)x->re * x->re) + (uint32_t)((int32_t)x->im * x->im);
	return s;
}

/* The subslot `where` is over. */
static void next(void)
{
	const uint32_t in = (uint32_t)(where % frame);

	if (where >= 0 && where < op->rssi.subslots) {
		/* At least half of it: a break in the reception. */
		e.rssi.subslot[in] = n >= SUBSLOT / 2 ? (int8_t)radio_dbm(sqrtf((float)(sum / n))) : ONRP_PHY_RSSI_NOT_MEASURED;
		radio_raw.level[in] = (uint16_t)lroundf(sqrtf((float)raw_sum / (float)MAX(raw_n, 1U)));
		radio_raw.peak[in] = (uint16_t)raw_peak;
		e.rssi.n = (uint8_t)(in + 1U);
		if (in + 1U == frame || where + 1 == op->rssi.subslots) report(where - in);
	}
	where++;
	sum = 0;
	n = 0;
	raw_sum = raw_n = raw_peak = 0;
}

static void begin(uint32_t cycle)
{
	const int64_t t = (int64_t)sdr_cycles64() - (int32_t)(sdr_cycles32() - cycle);

	nr_front_reset();
	at = (t - radio_cycles(op->start)) * 72 / 10000;
}

static void words(const uint32_t *w, uint32_t count)
{
	struct nr_ci *const x = radio_memory();

	while (count != 0U) {
		const uint32_t part = MIN(count, NR_STREAM_WORDS);

		raw(w, part);
		nr_front_next();
		const size_t got = nr_front(w, part, x, NR_STREAM_MEMORY);

		/* 128 us for all of it: in runs up to a subslot's end. */
		for (size_t i = 0; i < got;) {
			const int64_t left = (where + 1) * SUBSLOT - at;
			const size_t run = left <= 0 ? 0U : MIN(got - i, (size_t)left);
			const size_t before = at < where * SUBSLOT ? MIN(run, (size_t)(where * SUBSLOT - at)) : 0U;

			sum += power(&x[i + before], run - before);
			n += (uint32_t)(run - before);
			i += run;
			at += (int64_t)run;
			if (at >= (where + 1) * SUBSLOT) {
				if (where >= op->rssi.subslots) return;
				next();
			}
		}
		w += part;
		count -= part;
	}
}

static bool more(void) { return where < op->rssi.subslots && !phy_canceled() && phy_next_needs() > (int64_t)sdr_cycles64(); }

enum onrp_phy_result radio_rssi(const struct radio_op *o)
{
	static const struct stream_user user = {begin, words, more, NULL};
	const int64_t start = radio_cycles(o->start) - OPEN_EARLY;
	struct stream_stats stats;

	radio_rx_idle();
	op = o;
	if (radio_cycles(o->end) < (int64_t)sdr_cycles64()) {
		radio_count.late++;
		return ONRP_PHY_ERR_LATE;
	}
	if (radio_channel(o->channel) != 0) return ONRP_PHY_ERR_RADIO;
	frame = o->rssi.interval == ONRP_PHY_RSSI_HALF_FRAME ? 24U : 48U;
	where = 0;
	sum = 0;
	n = 0;
	memset(&e.rssi, 0, sizeof(e.rssi));
	const int64_t early = start - (int64_t)sdr_cycles64();

	if (early > 0) sdr_busy_wait_us((uint32_t)(early / RADIO_CYCLES_US));
	const int ret = stream_run(&user, &stats);

	radio_count.breaks += stats.breaks;
	if (stats.breaks != 0U) radio_count.why = stats.why;
	radio_count.busy_rssi = stats.busy;
	if (ret != 0) return ONRP_PHY_ERR_RADIO;
	if (phy_canceled()) return ONRP_PHY_ERR_CANCELED;
	if (e.rssi.n != 0U) report(where - e.rssi.n); /* ended early for the next operation: what there is */
	return ONRP_PHY_OK;
}
