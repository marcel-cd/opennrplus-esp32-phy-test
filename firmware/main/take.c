/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <esp_sdr/esp_sdr.h>

#include "listen.h"
#include "sdr_os.h"
#include "take.h"

const char *take(int64_t at, uint32_t words, uint32_t network_id, bool (*want)(const struct taken *t), struct taken *t)
{
	struct nr_ci *x = listen_memory();
	const char *miss = "nothing found";
	struct esp_sdr_rx_span span;
	size_t n = 0;

	if (x == NULL || esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, words, (uint64_t)at, 20000U, NULL, NULL, &span) != 0) return "radio";
	nr_front_reset();
	for (unsigned int s = 0; s < span.segs; s++) n = nr_front(span.seg[s].words, span.seg[s].count, x, NR_STREAM_MEMORY);
	t->p = (struct nr_packet){0};
	for (size_t i = 0; nr_find(x, n, i, &t->p) == 0; i = t->p.start + 200U) {
		miss = "no header";
		if (nr_header(x, n, &t->p) != 0) continue;
		miss = "another packet";
		t->at = (int64_t)span.t0 + (int64_t)(t->p.start * 10000U / 72U); /* 240 / 1.728 */
		t->len = 0;
		if (!want(t)) continue;
		miss = "no data";
		t->len = nr_data(x, n, &t->p, network_id, t->data);
		if (t->len > 0 && want(t)) return NULL;
	}
	return miss;
}

int64_t clock_here(const struct clock *c, int64_t cycles) { return cycles + cycles / 1000 * c->ppb / 1000000; }

void clock_start(struct clock *c, int64_t at, int64_t period)
{
	*c = (struct clock){.next = at + period, .period = period};
}

int64_t clock_heard(struct clock *c, int64_t at)
{
	const int64_t error = at - c->next;

	/* The first one gives the clocks' difference, the later ones correct it less and less, down to 1/8. */
	c->heard++;
	c->ppb += error * 1000000 / (c->period / 1000) / (int64_t)(c->row + 1U) / (int64_t)MIN(c->heard, 8U);
	c->next += (c->heard == 1U ? error : error / 2) + clock_here(c, c->period);
	c->row = 0;
	return error;
}

void clock_missed(struct clock *c)
{
	c->row++;
	c->next += clock_here(c, c->period);
}

void clock_sleep(int64_t until)
{
	const int64_t ms = (until - (int64_t)sdr_cycles64()) / 240000 - 5;

	if (ms > 0) sdr_sleep_ms((uint32_t)ms);
}
