/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* The turbo decoder's inner loops in C: the reference of nr_turbo_s3.S, lane by lane. */
#include "nr.h"
#include "nr_turbo_kernels.h"

static inline int16_t sat(int32_t v) { return (int16_t)NR_MAX(NR_MIN(v, 32767), -32768); }

static void gammas(int32_t x, int32_t z, const int16_t *sx, const int16_t *sz, int16_t *g)
{
	/* products keep their lower 16 bits, as the vector instruction does (-32768 only) */
	for (int i = 0; i < 8; i++) g[i] = sat((int16_t)(x * sx[i]) + (int16_t)(z * sz[i]));
}

static void beta(const int16_t *x, const int16_t *z, int16_t *b, uint32_t k, const int16_t *c)
{
	for (; k != 0U; k--, b -= 8) {
		int16_t g[8], n[8];

		gammas(*x--, *z--, &c[8 * KC_SXB], &c[8 * KC_SZB], g);
		for (int i = 0; i < 8; i++) n[i] = NR_MAX(sat(b[i / 2] + g[i]), sat(b[4 + i / 2] - g[i]));
		for (int i = 0; i < 8; i++) b[i - 8] = sat(n[i] - n[0]);
	}
}

static void alpha(const int16_t *x, const int16_t *z, int16_t *b, uint32_t k, const int16_t *c)
{
	int16_t a[8];

	for (int i = 0; i < 8; i++) a[i] = c[8 * KC_START + i];
	for (; k != 0U; k--, b += 8) {
		int16_t g[8], p[8], q[8], m0[8], m1[8];

		gammas(*x++, *z++, &c[8 * KC_SXA], &c[8 * KC_SZA], g);
		for (int i = 0; i < 8; i++) { /* into state i: from an even and from an odd state */
			const bool one = c[8 * KC_ONE_BIT + i] != 0;

			p[i] = sat(a[2 * (i % 4)] + g[i]);
			q[i] = sat(a[2 * (i % 4) + 1] - g[i]);
			m0[i] = sat((one ? q[i] : p[i]) + b[8 + i]);
			m1[i] = sat((one ? p[i] : q[i]) + b[8 + i]);
		}
		for (int i = 0; i < 4; i++) {
			b[2 * i] = NR_MAX(m0[i], m0[i + 4]);
			b[2 * i + 1] = NR_MAX(m1[i], m1[i + 4]);
		}
		for (int i = 0; i < 8; i++) a[i] = NR_MAX(p[i], q[i]);
		const int16_t a0 = a[0];

		for (int i = 0; i < 8; i++) a[i] = sat(a[i] - a0);
	}
}

static void llr(const int16_t *b, const int16_t *in, int16_t *out, int16_t *ext, uint32_t n, const int16_t *c)
{
	(void)c;
	for (n *= 8U; n != 0U; n--, b += 8) {
		const int16_t m0 = NR_MAX(NR_MAX(b[0], b[2]), NR_MAX(b[4], b[6]));
		const int16_t m1 = NR_MAX(NR_MAX(b[1], b[3]), NR_MAX(b[5], b[7]));
		const int16_t l = (int16_t)((sat(m0 - m1) * 2) >> 2);

		*out++ = l;
		*ext++ = (int16_t)((sat(l - *in++) * 3) >> 2);
	}
}

static void add(const int16_t *a, const int16_t *b, int16_t *out, uint32_t n, const int16_t *c)
{
	for (n *= 8U; n != 0U; n--) {
		const int16_t v = sat(*a++ + *b++);

		*out++ = NR_MAX(NR_MIN(v, c[8 * KC_TOP]), c[8 * KC_BOTTOM]);
	}
}

static void pack(const int16_t *l, uint8_t *out, uint32_t n, const int16_t *c)
{
	for (; n != 0U; n--, l += 8) {
		int32_t v = 0;

		for (int i = 0; i < 8; i++) v += l[i] < 0 ? c[8 * KC_WEIGHT + i] : 0;
		*out++ = (uint8_t)v;
	}
}

const struct nr_turbo_kernels nr_turbo_c = {beta, alpha, llr, add, pack};
