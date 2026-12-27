/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* The next packet's start and frequency error, by the STF: 7 repetitions of 16 samples with the
 * cover 1 -1 1 1 -1 -1 -1 (TS 103 636-3 5.2.2, 6.3.7). */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "nr.h"
#include "nr_kernels.h"
#include "nr_tables.h"

#define LAG        16U
#define STF        112U
#define SYNC_MIN   0.45f /* signal / (signal + noise): 0 dB is 0.5; noise alone stays below 0.3 */
#define COARSE_MIN 0.40f /* the same, up to 2 samples beside the start */
#define POWER_MIN  96    /* of the search's sums: below it only their rounding */
#define REACH      6U    /* samples the search may be off */
#define NEXT       28U   /* fours of samples that one place needs */
#define CHUNK      64U

/* Exact at one place: correlation, energy of the first 96 and of the last 96 of 112 samples. */
static float quality(const struct nr_ci *x, struct nr_packet *p)
{
	static const int8_t change[6] = {-1, -1, 1, -1, 1, 1}; /* the cover's sign to the next repetition */
	float re = 0.0f, im = 0.0f, first = 0.0f, second = 0.0f;

	for (unsigned int g = 0; g < 7U; g++, x += LAG) {
		int64_t r = 0, i = 0, e = 0;

		for (unsigned int k = 0; k < LAG; k++) {
			const struct nr_ci a = x[k], b = x[k + LAG];

			e += a.re * a.re + a.im * a.im;
			if (g == 6U) continue;
			r += (int64_t)(b.re * a.re) + b.im * a.im;
			i += (int64_t)(b.im * a.re) - b.re * a.im;
		}
		if (g < 6U) {
			re += change[g] * (float)r;
			im += change[g] * (float)i;
			first += (float)e;
		}
		if (g > 0U) second += (float)e;
	}
	p->cfo = atan2f(im, re) / (float)LAG;
	p->level = sqrtf(second / 96.0f);
	return sqrtf((re * re + im * im) / (first * second + 1.0f));
}

/* The start within REACH of at: the largest correlation with the STF itself. */
static size_t refine(const struct nr_ci *x, size_t n, size_t at, float cfo)
{
	static int16_t ref[4U * STF] __attribute__((aligned(16)));
	static int32_t sums[2U * REACH + 1U][2];
	const size_t lo = at > REACH ? at - REACH : 0U, hi = NR_MIN(at + REACH, n - STF - 4U);
	const float c = cosf(cfo), s = sinf(cfo);
	float wr = 1.0f, wi = 0.0f, best = -1.0f;

	for (unsigned int i = 0; i < STF; i++) { /* conj(stf turned by the frequency error) */
		const float re = nr_stf[2U * i], im = nr_stf[2U * i + 1U], t = wr * c - wi * s;
		const int16_t a = (int16_t)(re * wr - im * wi), b = (int16_t)-(re * wi + im * wr);

		ref[2U * i] = a;
		ref[2U * i + 1U] = (int16_t)-b;
		ref[2U * STF + 2U * i] = b;
		ref[2U * STF + 2U * i + 1U] = a;
		wi = wr * s + wi * c;
		wr = t;
	}
	nr_use->dots(&x[lo].re, sizeof(*x), ref, STF / 4U, sums, (uint32_t)(hi - lo + 1U));
	for (size_t t = lo; t <= hi; t++) {
		const float re = (float)sums[t - lo][0], im = (float)sums[t - lo][1], m = re * re + im * im;

		if (m > best) {
			best = m;
			at = t;
		}
	}
	return at;
}

/* The best place from *from on, up to an STF after the first good one; *from goes behind it. */
static int coarse(const struct nr_ci *x, size_t n, size_t *from, size_t *at, float *cfo)
{
	static int32_t v[NEXT + CHUNK][3];
	size_t t = (*from + 3U) / 4U * 4U;
	const size_t end = n / 4U * 4U; /* corr reads LAG samples on */
	int32_t re = 0, im = 0, first = 0, second = 0;
	float best = 0.0f;

	if (t + 4U * (NEXT + 1U) + LAG > end) return -1;
	nr_use->corr(&x[t], v, NEXT);
	for (unsigned int j = 0; j < 24U; j++) {
		const int32_t sign = j < 8U || (j >= 12U && j < 16U) ? -1 : 1;

		re += sign * v[j][0];
		im += sign * v[j][1];
		first += v[j][2];
		second += v[j + 4U][2];
	}
	for (;;) {
		const size_t ahead = t + 4U * NEXT, fit = ahead + LAG < end ? (end - LAG - ahead) / 4U : 0U;
		const uint32_t count = (uint32_t)NR_MIN(fit, CHUNK);

		if (count == 0U) break;
		nr_use->corr(&x[ahead], &v[NEXT], count);
		for (uint32_t j = 0; j < count; j++, t += 4U) {
			int32_t (*const r)[3] = &v[j];
			const uint32_t size = (uint32_t)abs(re) + (uint32_t)abs(im), low = (uint32_t)NR_MIN(first, second);

			/* size is at least the correlation, 0.375 below COARSE_MIN: most places end here */
			if (size > (low >> 2) + (low >> 3) && first > POWER_MIN) {
				const float a = (float)re, b = (float)im, e = (float)first * (float)second;
				const float m = (a * a + b * b) / e;

				if (m > NR_MAX(COARSE_MIN * COARSE_MIN, best)) {
					best = m;
					*at = t;
					*cfo = atan2f(b, a) / (float)LAG;
				}
			}
			if (best > 0.0f && t > *at + STF) {
				*from = t;
				return 0;
			}
			/* one on: the ends, and three places where the cover changes the sign */
			re += r[0][0] + r[24][0] + 2 * (r[12][0] - r[8][0] - r[16][0]);
			im += r[0][1] + r[24][1] + 2 * (r[12][1] - r[8][1] - r[16][1]);
			first += r[24][2] - r[0][2];
			second += r[28][2] - r[4][2];
		}
		memmove(v, &v[count], NEXT * sizeof(v[0]));
	}
	*from = t;
	return best > 0.0f ? 0 : -1;
}

int nr_find(const struct nr_ci *x, size_t n, size_t from, struct nr_packet *p)
{
	size_t at = 0;
	float cfo = 0.0f;

	while (coarse(x, n, &from, &at, &cfo) == 0) {
		p->start = refine(x, n, at, cfo);
		p->sync = quality(&x[p->start], p);
		if (p->sync > SYNC_MIN) return 0;
	}
	return -1;
}
