/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* 16 MS/s to 1.728 MS/s. Step 1: times j^n (the channel is at -fs/4) and a 7 tap triangle, by 4.
 * Step 2: 54 phases, 4 MS/s x 54 / 125; the tables hold the phases in the order they are used. */
#include <string.h>

#include "nr.h"
#include "nr_kernels.h"
#include "nr_tables.h"

#define ROUNDS 64U                               /* of step 1 at a time */
#define ROOM   (4U * ROUNDS + NR_POLY_TAPS + 8U) /* what step 2 leaves, and the new ones */
#define VEC    __attribute__((aligned(16)))

static int16_t re[ROOM + 16U] VEC, im[ROOM + 16U] VEC, last[8] VEC; /* + 16: vectors read on */
static uint32_t left[NR_STEP1_WORDS] VEC, part[NR_STEP1_WORDS] VEC;
static size_t mid_n, made; /* samples in re and im; in out */
static unsigned int left_n, phase, skip; /* skip: the next output's first sample in re and im */

void nr_front_reset(void)
{
	memset(re, 0, sizeof(re));
	memset(im, 0, sizeof(im));
	memset(last, 0, sizeof(last));
	mid_n = NR_POLY_TAPS; /* the filter's start: silence */
	skip = 1U;
	made = phase = left_n = 0;
}

void nr_front_next(void) { made = 0; }

static void second(struct nr_ci *out, size_t max)
{
	while (made < max && skip + NR_POLY_TAPS <= mid_n) {
		/* Up to the tables' end, and as long as the inputs last: at most 3 (2.31) an output. */
		const size_t n = NR_MIN(NR_MIN(54U - phase, max - made), (mid_n - NR_POLY_TAPS - skip) / 3U + 1U);

		nr_use->step2(&re[skip], &im[skip], &nr_poly[phase * NR_POLY_TAPS], &nr_poly_step[phase], &out[made],
			      (uint32_t)n);
		for (size_t i = 0; i < n; i++) skip += nr_poly_step[phase + i] / 2U;
		made += n;
		phase = (phase + (unsigned int)n) % 54U;
	}
	const size_t drop = NR_MIN(skip, mid_n) & ~(size_t)3U; /* step 1 writes 4 at a time */

	memmove(re, &re[drop], (mid_n - drop) * sizeof(re[0]));
	memmove(im, &im[drop], (mid_n - drop) * sizeof(im[0]));
	mid_n -= drop;
	skip -= (unsigned int)drop;
}

static void first(const uint32_t *words, size_t rounds)
{
	nr_use->step1(words, &re[mid_n], &im[mid_n], (uint32_t)rounds, last);
	mid_n += 4U * rounds;
}

size_t nr_front(const uint32_t *words, size_t count, struct nr_ci *out, size_t max)
{
	while (left_n != 0U && count != 0U) {
		left[left_n++] = *words++;
		count--;
		if (left_n == NR_STEP1_WORDS) {
			first(left, 1U);
			left_n = 0;
		}
	}
	while (count >= NR_STEP1_WORDS && made < max) {
		size_t n = NR_MIN(count / NR_STEP1_WORDS, (ROOM - mid_n) / 4U);

		if ((uintptr_t)words % 16U != 0U) {
			memcpy(part, words, sizeof(part));
			first(part, n = 1U);
		} else {
			first(words, n);
		}
		words += n * NR_STEP1_WORDS;
		count -= n * NR_STEP1_WORDS;
		second(out, max);
	}
	while (count-- != 0U && made < max) left[left_n++] = *words++;
	return made;
}
