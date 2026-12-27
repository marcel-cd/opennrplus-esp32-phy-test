/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/*
 * The turbo decoder's inner loops, 8 values of 16 bits at a time; two versions that give the same
 * bits: nr_turbo_c (nr_turbo_c.c) and, on the ESP32-S3, nr_turbo_s3 (nr_turbo_s3.S).
 * Additions saturate. Vectors at multiples of 16 octets, except x and z.
 *
 * States 2t and 2t + 1 lead to t and t + 4: with g(t) = +-x +-z, the branch 2t -> t adds g,
 * 2t -> t + 4 and 2t + 1 -> t take it away, 2t + 1 -> t + 4 adds it. Metrics are twice the LLR.
 */
#ifndef NR_TURBO_KERNELS_H_
#define NR_TURBO_KERNELS_H_

#include <stdint.h>

/* Vectors in nr_turbo_const. */
enum { KC_SXB, KC_SZB, KC_SXA, KC_SZA, KC_ONE_BIT, KC_START, KC_TWO, KC_THREE, KC_TOP, KC_BOTTOM, KC_WEIGHT, KC_UNIT, KC_N };
extern const int16_t nr_turbo_const[KC_N][8];

struct nr_turbo_kernels {
	/* Backward: x, z at bit k - 1; beta at step k, which is set; writes steps k - 1 to 0. */
	void (*beta)(const int16_t *x, const int16_t *z, int16_t *beta, uint32_t k, const int16_t *c);
	/* Forward: every step's beta becomes the best metrics {bit 0, bit 1} four times. */
	void (*alpha)(const int16_t *x, const int16_t *z, int16_t *beta, uint32_t k, const int16_t *c);
	/* n vectors of 8 bits: llr, and ext = 3/4 (llr - in). */
	void (*llr)(const int16_t *pairs, const int16_t *in, int16_t *llr, int16_t *ext, uint32_t n, const int16_t *c);
	/* out = a + b within KC_BOTTOM..KC_TOP. */
	void (*add)(const int16_t *a, const int16_t *b, int16_t *out, uint32_t n, const int16_t *c);
	/* One octet of hard bits a vector. */
	void (*pack)(const int16_t *llr, uint8_t *out, uint32_t n, const int16_t *c);
};

extern const struct nr_turbo_kernels nr_turbo_c;
#ifdef __XTENSA__
extern const struct nr_turbo_kernels nr_turbo_s3;
#endif
/* The ones in use. */
extern const struct nr_turbo_kernels *nr_turbo_use;

#endif
