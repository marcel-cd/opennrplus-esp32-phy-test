/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <stdlib.h>
#include <string.h>

#include "trigger.h"

/* exp(+j 2 pi n / 8) in Q7: moves the channel from -2 MHz to 0 at 16 MS/s. */
static const int16_t mix_i[8] = {128, 91, 0, -91, -128, -91, 0, 91};
static const int16_t mix_q[8] = {0, 91, 128, 91, 0, -91, -128, -91};

static int by_value(const void *a, const void *b)
{
	const uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;

	return (x > y) - (x < y);
}

void trigger_measure(const struct esp_sdr_rx_span *span, struct trigger_result *out)
{
	static uint32_t power[TRIG_BLOCKS], sorted[TRIG_BLOCKS];
	uint32_t n = 0, blocks = 0;
	int32_t si = 0, sq = 0;
	uint64_t sum = 0;

	for (unsigned int s = 0; s < span->segs; s++) {
		for (uint32_t j = 0; j < span->seg[s].count; j++) {
			const uint32_t w = span->seg[s].words[j];
			const int32_t i = esp_sdr_rx_i(w), q = esp_sdr_rx_q(w);
			const unsigned int p = n & 7U;

			si += i * mix_i[p] - q * mix_q[p];
			sq += i * mix_q[p] + q * mix_i[p];
			n++;
			if ((n & 7U) == 0U) { /* 8 samples summed: a 2 MHz wide low-pass */
				si >>= 7;
				sq >>= 7;
				sum += (uint32_t)(si * si) + (uint32_t)(sq * sq);
				si = 0;
				sq = 0;
			}
			if (n % TRIG_BLOCK == 0U && blocks < TRIG_BLOCKS) {
				power[blocks++] = (uint32_t)(sum / (TRIG_BLOCK / 8U));
				sum = 0;
			}
		}
	}
	memset(out, 0, sizeof(*out));
	if (blocks == 0U) return;
	memcpy(sorted, power, blocks * sizeof(power[0]));
	qsort(sorted, blocks, sizeof(sorted[0]), by_value);
	out->median = sorted[blocks / 2U];
	out->peak = sorted[blocks - 1U];
	while (power[out->rise] < out->peak / 2U) out->rise++;
}
