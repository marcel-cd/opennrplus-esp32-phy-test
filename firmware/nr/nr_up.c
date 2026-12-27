/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* 1.728 to 40 MS/s. Step 1: 125 phases, 1.728 MS/s x 125 / 54 = 4 MS/s, with the receive filter's
 * loop (nr_front.c) and 16 taps. Step 2: by 10, 4 taps, and the radio's words. */
#include <string.h>

#include "nr_kernels.h"
#include "nr_tables.h"
#include "nr_up.h"

#define OUT  125U /* samples of step 1 at a time: every phase once */
#define IN   54U  /* which take this many */
#define ROOM (IN + NR_POLY_TAPS + 16U) /* + 16: vectors read on */
#define KEEP 5U   /* samples a round of step 2 reads; it goes on by 2 */
#define VEC  __attribute__((aligned(16)))

static const struct nr_ci *from;
static ptrdiff_t from_n, at; /* at: the first filter tap's sample, from -(NR_UP_TAPS - 1) on */
static struct nr_ci mid[OUT + KEEP + 3U] VEC;
static size_t mid_n, mid_at;

size_t nr_up_words(size_t n)
{
	/* The last sample's place, both filters' length after it. */
	const size_t words = (n * 625U + 26U) / 27U + 10U * (125U * NR_UP_TAPS / 54U) + 40U;

	return (words + NR_UP_UNIT - 1U) / NR_UP_UNIT * NR_UP_UNIT;
}

void nr_up_start(const struct nr_ci *x, size_t n)
{
	from = x;
	from_n = (ptrdiff_t)n;
	at = 1 - (ptrdiff_t)NR_UP_TAPS;
	memset(mid, 0, 3U * sizeof(mid[0])); /* step 2's start: silence */
	mid_n = 3U;
	mid_at = 0;
}

/* One round of step 1: OUT samples to `to`, the first filter tap at sample `begin_at` of the packet. */
static void round_at(ptrdiff_t begin_at, struct nr_ci *to)
{
	static int16_t re[ROOM] VEC, im[ROOM] VEC;
	const ptrdiff_t need = (ptrdiff_t)(IN + NR_UP_TAPS); /* the taps after these are 0 */
	const ptrdiff_t begin = NR_MIN(NR_MAX(-begin_at, 0), need), end = NR_MAX(NR_MIN(from_n - begin_at, need), begin);

	for (ptrdiff_t i = 0; i < begin; i++) re[i] = im[i] = 0;
	for (ptrdiff_t i = begin; i < end; i++) {
		re[i] = from[begin_at + i].re;
		im[i] = from[begin_at + i].im;
	}
	for (ptrdiff_t i = end; i < need; i++) re[i] = im[i] = 0;
	nr_use->step2(re, im, nr_up_poly, nr_up_step, to, OUT);
}

static void first(void)
{
	mid_n -= mid_at;
	for (size_t i = 0; i < mid_n; i++) mid[i] = mid[mid_at + i];
	mid_at = 0;
	round_at(at, &mid[mid_n]);
	at += IN;
	mid_n += OUT;
}

void nr_up_next(uint32_t *to, size_t count)
{
	while (count >= NR_UP_UNIT) {
		if (mid_n - mid_at < KEEP) first();
		const size_t n = NR_MIN((mid_n - mid_at - KEEP) / 2U + 1U, count / NR_UP_UNIT);

		nr_use->up(&mid[mid_at], nr_up_table, to, (uint32_t)n);
		mid_at += 2U * n;
		to += n * NR_UP_UNIT;
		count -= n * NR_UP_UNIT;
	}
}

struct place {
	size_t word;
	float power;
};

#define SHORTEST (NR_UP_BANK / 64U / NR_UP_UNIT * NR_UP_UNIT + 2U * NR_UP_UNIT) /* 280: the radio's 256 and a hole */
#define PLACES   80U

/* Where a bank may begin, with the signal's power in the hole before it: the hole is in a symbol's guard interval
 * (8 samples; a receiver's window starts at 5 or later), or after the packet. */
static size_t places(size_t words, struct place *p)
{
	size_t n = 0;

	for (size_t word = SHORTEST; word + SHORTEST <= words && n < PLACES - 2U; word += NR_UP_UNIT) {
		const float middle = ((float)word - 0.5f * (float)NR_UP_HOLE - NR_UP_LEAD) * 0.0432f; /* 27 / 625 */
		const ptrdiff_t i = (ptrdiff_t)middle;
		const float part = middle - (float)i, into = (float)((i - 112) % 72) + part;

		if (middle < 112.0f || into < 1.5f || into > 4.0f || i + 1 >= from_n) continue;
		const float re = (1.0f - part) * from[i].re + part * from[i + 1].re;
		const float im = (1.0f - part) * from[i].im + part * from[i + 1].im;

		p[n++] = (struct place){word, re * re + im * im};
	}
	p[n++] = (struct place){words, 0.0f};
	p[n++] = (struct place){words + SHORTEST, 0.0f};
	return n;
}

static bool fits(size_t begin, size_t end) { return end >= begin + SHORTEST && end <= begin + NR_UP_BANK; }

int nr_up_plan(const struct nr_ci *x, size_t n, struct nr_up_plan *plan)
{
	struct place *p = nr_scratch(); /* 12 kB; this needs less than 1 */
	size_t end[3] = {0};
	float least = 0.0f;

	if (n < 3U * 72U + 112U) return -1;
	const size_t words = nr_up_words(n);

	nr_up_start(x, n);
	const size_t many = places(words, p);

	for (size_t i = 0; i < many; i++) {
		for (size_t j = i + 1U; j < many; j++) {
			const size_t last = p[j].word < words ? words : p[j].word + SHORTEST;
			const float power = p[i].power + p[j].power;

			if (!fits(0, p[i].word) || !fits(p[i].word, p[j].word) || !fits(p[j].word, last)) continue;
			if (end[0] != 0U && power >= least) continue;
			end[0] = p[i].word, end[1] = p[j].word, end[2] = last;
			least = power;
		}
	}
	if (end[0] == 0U) return -1;
	for (size_t b = 0, begin = 0; b < 3U; begin = end[b++]) {
		plan->begin[b] = begin;
		plan->made[b] = end[b] - begin;
		plan->counts[b] = end[b] - begin - (b < 2U ? NR_UP_HOLE : 0U);
	}
	return 0;
}

int nr_up_banks(const struct nr_ci *x, size_t n, uint32_t *const banks[3], size_t counts[3])
{
	struct nr_up_plan plan;

	if (nr_up_plan(x, n, &plan) != 0) return -1;
	for (size_t b = 0; b < 3U; b++) {
		nr_up_next(banks[b], plan.made[b]);
		counts[b] = plan.counts[b];
	}
	return 0;
}

size_t nr_up_middle(const struct nr_ci *x, size_t n, size_t begin, size_t end, struct nr_ci *out)
{
	const size_t rounds = (nr_up_words(n) / 10U + KEEP + 2U * SHORTEST / 10U + OUT - 1U) / OUT;
	const ptrdiff_t tap = (ptrdiff_t)NR_UP_TAPS - 1;

	nr_up_start(x, n);
	if (out == NULL) return 3U + rounds * OUT;
	if (begin == 0U) memset(out, 0, 3U * sizeof(out[0]));
	for (size_t r = 0; r < rounds; r++) {
		const ptrdiff_t to = (ptrdiff_t)(r * IN) - tap;

		if (to + (ptrdiff_t)(IN + NR_UP_TAPS) <= (ptrdiff_t)begin || to >= (ptrdiff_t)end) continue;
		round_at(to, &out[3U + r * OUT]);
	}
	return 3U + rounds * OUT;
}

void nr_up_from(const struct nr_ci *middle, size_t word, uint32_t *to, size_t count)
{
	nr_use->up(&middle[word / 10U], nr_up_table, to, (uint32_t)(count / NR_UP_UNIT));
}
