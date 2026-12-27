/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/*
 * The signal path's inner loops, 8 values of 16 bits at a time; two versions that give the same
 * bits: nr_kernels_c (nr_kernels_c.c) and, on the ESP32-S3, nr_kernels_s3 (nr_front_s3.S,
 * nr_symbol_s3.S, nr_up_s3.S). Products are shifted right (rounded down) and keep their lower 16 bits; additions
 * saturate. n counts vectors: 4 complex values. Pointers at multiples of 16 octets unless it says "any".
 */
#ifndef NR_KERNELS_H_
#define NR_KERNELS_H_

#include <stdint.h>

#include "nr.h"

#define NR_STEP1_WORDS 16U /* step1's unit: 16 words to 4 samples */

struct nr_kernels {
	/* 16 MS/s words times j^k, 7 tap triangle, by 4: 4 re and 4 im a round (at multiples of 8
	 * octets); last: the last 4 words, unpacked, for the next call. */
	void (*step1)(const uint32_t *words, int16_t *re, int16_t *im, uint32_t rounds, int16_t *last);
	/* n samples of 24 taps from coef on; after each, re and im (any) go on by *step octets. */
	void (*step2)(const int16_t *re, const int16_t *im, const int16_t *coef, const uint8_t *step,
		      struct nr_ci *out, uint32_t n);
	/* Per vector of x: {re, im} of sum x[i + 16] conj(x[i]), and sum |x[i]|^2, all >> 6. */
	void (*corr)(const struct nr_ci *x, int32_t (*out)[3], uint32_t n);
	/* count times: sums of u * ab[0..n) and u * ab[n..2n), >> 14; then u (any) goes on by step octets. */
	void (*dots)(const int16_t *u, uint32_t step, const int16_t *ab, uint32_t n, int32_t (*out)[2], uint32_t count);
	/* out = in (any) * by >> shift, complex; by goes on by by_step octets a vector. */
	void (*turn)(const struct nr_ci *in, const struct nr_ci *by, struct nr_ci *out, uint32_t n, uint32_t shift,
		     uint32_t by_step);
	/* 64 points / 4, in order; t is written over. */
	void (*fft)(struct nr_ci *t, struct nr_ci *out, const int16_t *table);
	/* 56 cells: h = a + part (b - a); z = y conj(h) >> 15 within +-NR_SOFT_TOP. */
	void (*equal)(const struct nr_ci *y, const struct nr_ci *ab, struct nr_ci *h, struct nr_ci *z, int32_t part);
	/* 56 cells, 16-QAM's second bits: ring |h|^2 >> 26, less |re z| and |im z|. */
	void (*ring)(const struct nr_ci *h, const struct nr_ci *z, struct nr_ci *out, int32_t ring);
	/* Changes the sign where a bit is 1 (lowest first); pairs of vectors. */
	void (*flip)(int16_t *soft, const uint16_t *bits, uint32_t pairs);
	/* 4 to 40 MS/s and into the radio's words: n rounds of 20 words from x[0..4] (any), x going on
	 * by 2; table: nr_up_table (pc/gen_tables.py says what is in it). */
	void (*up)(const struct nr_ci *x, const int16_t *table, uint32_t *words, uint32_t n);
};

extern const struct nr_kernels nr_kernels_c;
#ifdef __XTENSA__
extern const struct nr_kernels nr_kernels_s3;
#endif
/* The ones in use. */
extern const struct nr_kernels *nr_use;

#endif
