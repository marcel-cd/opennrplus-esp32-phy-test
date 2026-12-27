/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* The signal path's inner loops in C: the reference of nr_front_s3.S, nr_symbol_s3.S and nr_up_s3.S. */
#include "nr_kernels.h"

static inline int16_t sat(int32_t v) { return (int16_t)NR_MAX(NR_MIN(v, 32767), -32768); }

static inline struct nr_ci times(struct nr_ci a, struct nr_ci b, uint32_t shift)
{
	return (struct nr_ci){(int16_t)(((int64_t)a.re * b.re - (int64_t)a.im * b.im) >> shift),
			      (int16_t)(((int64_t)a.re * b.im + (int64_t)a.im * b.re) >> shift)};
}

/* conj(a) b */
static inline struct nr_ci conj_times(struct nr_ci a, struct nr_ci b, uint32_t shift)
{
	return (struct nr_ci){(int16_t)(((int64_t)a.re * b.re + (int64_t)a.im * b.im) >> shift),
			      (int16_t)(((int64_t)a.re * b.im - (int64_t)a.im * b.re) >> shift)};
}

static inline struct nr_ci plus(struct nr_ci a, struct nr_ci b)
{
	return (struct nr_ci){sat(a.re + b.re), sat(a.im + b.im)};
}

static inline struct nr_ci less(struct nr_ci a, struct nr_ci b)
{
	return (struct nr_ci){sat(a.re - b.re), sat(a.im - b.im)};
}

static void step1(const uint32_t *w, int16_t *re, int16_t *im, uint32_t rounds, int16_t *last)
{
	/* On {q0 i0 q1 i1 q2 i2 q3 i3}: the triangle's falling half with these words' j^k, and the
	 * rising half on the words before. re takes the places 1 2 5 6, im 0 3 4 7. */
	static const int16_t now[8] = {3, 3, -2, 2, -1, -1, 0, 0}, before[8] = {1, 1, -2, 2, -3, -3, 4, -4};

	for (uint32_t k = 0; k < 4U * rounds; k++, w += 4) {
		int16_t s[8];

		for (unsigned int i = 0; i < 8U; i++) {
			const int16_t v = (int16_t)(i % 2U ? (w[i / 2U] >> 10) << 6 : w[i / 2U] << 6);

			s[i] = (int16_t)(((v * now[i]) >> 6) + ((last[i] * before[i]) >> 6));
			last[i] = v;
		}
		*re++ = (int16_t)(s[1] + s[2] + s[5] + s[6]);
		*im++ = (int16_t)(s[0] + s[3] + s[4] + s[7]);
	}
}

static void step2(const int16_t *re, const int16_t *im, const int16_t *coef, const uint8_t *step, struct nr_ci *out,
		  uint32_t n)
{
	for (; n != 0U; n--, coef += 24, step++) {
		int64_t a = 0, b = 0;

		for (unsigned int i = 0; i < 24U; i++) {
			a += re[i] * coef[i];
			b += im[i] * coef[i];
		}
		*out++ = (struct nr_ci){sat((int32_t)(a >> 15)), sat((int32_t)(b >> 15))};
		re += *step / 2U;
		im += *step / 2U;
	}
}

static int32_t down(int64_t v, uint32_t shift)
{
	v >>= shift;
	return (int32_t)NR_MAX(NR_MIN(v, INT32_MAX), INT32_MIN);
}

static void corr(const struct nr_ci *x, int32_t (*out)[3], uint32_t n)
{
	for (; n != 0U; n--, out++) {
		int64_t re = 0, im = 0, e = 0;

		for (unsigned int i = 0; i < 4U; i++, x++) {
			const struct nr_ci b = x[16];

			re += (int64_t)x->re * b.re + (int64_t)x->im * b.im;
			im += (int64_t)(int16_t)-x->im * b.re + (int64_t)x->re * b.im;
			e += (int64_t)x->re * x->re + (int64_t)x->im * x->im;
		}
		(*out)[0] = down(re, 6U);
		(*out)[1] = down(im, 6U);
		(*out)[2] = down(e, 6U);
	}
}

static void dots(const int16_t *u, uint32_t step, const int16_t *ab, uint32_t n, int32_t (*out)[2], uint32_t count)
{
	for (; count != 0U; count--, u += step / 2U, out++) {
		int64_t a = 0, b = 0;

		for (uint32_t i = 0; i < 8U * n; i++) {
			a += u[i] * ab[i];
			b += u[i] * ab[8U * n + i];
		}
		(*out)[0] = down(a, 14U);
		(*out)[1] = down(b, 14U);
	}
}

static void turn(const struct nr_ci *in, const struct nr_ci *by, struct nr_ci *out, uint32_t n, uint32_t shift,
		 uint32_t by_step)
{
	for (; n != 0U; n--, by += by_step / 4U) {
		for (unsigned int i = 0; i < 4U; i++) *out++ = times(*in++, by[i], shift);
	}
}

/* Radix 4: a, b, c, d to y[0..3], without the factors. */
static inline void four(struct nr_ci a, struct nr_ci b, struct nr_ci c, struct nr_ci d, struct nr_ci *y)
{
	const struct nr_ci s = plus(a, c), e = less(a, c), t = plus(b, d), u = less(b, d);
	const struct nr_ci v = times(u, (struct nr_ci){0, -32768}, 15U); /* -j u */

	y[0] = plus(s, t);
	y[1] = plus(e, v);
	y[2] = less(s, t);
	y[3] = less(e, v);
}

static void fft(struct nr_ci *t, struct nr_ci *out, const int16_t *table)
{
	const struct nr_ci *w2 = (const struct nr_ci *)&table[16], *w1 = &w2[12];
	struct nr_ci y[4];

	for (unsigned int i = 0; i < 32U; i++) { /* 16 butterflies over 64 points, then 4 x 4 over 16 */
		const unsigned int q = i < 16U ? 16U : 4U;
		struct nr_ci *a = i < 16U ? &t[i] : &t[(i - 16U) / 4U * 16U + i % 4U];
		const struct nr_ci *w = i < 16U ? &w1[i / 4U * 12U + i % 4U] : &w2[i % 4U];

		four(a[0], a[q], a[2U * q], a[3U * q], y);
		a[0] = (struct nr_ci){(int16_t)(y[0].re >> 1), (int16_t)(y[0].im >> 1)};
		for (unsigned int k = 1; k < 4U; k++) a[k * q] = times(y[k], w[4U * (k - 1U)], 15U);
	}
	for (unsigned int i = 0; i < 16U; i++) {
		const struct nr_ci *a = &t[i % 4U * 16U + i / 4U * 4U];

		four(a[0], a[1], a[2], a[3], y);
		for (unsigned int k = 0; k < 4U; k++) out[16U * k + i] = y[k];
	}
}

static inline int16_t within(int16_t v) { return NR_MAX(NR_MIN(v, NR_SOFT_TOP), -NR_SOFT_TOP); }

static void equal(const struct nr_ci *y, const struct nr_ci *ab, struct nr_ci *h, struct nr_ci *z, int32_t part)
{
	for (unsigned int i = 0; i < 56U; i++, ab++) {
		const struct nr_ci d = less(ab[56], ab[0]);
		const struct nr_ci v = plus(ab[0], (struct nr_ci){(int16_t)((d.re * part) >> 15), (int16_t)((d.im * part) >> 15)});
		const struct nr_ci r = conj_times(v, *y++, 15U);

		*h++ = v;
		*z++ = (struct nr_ci){within(r.re), within(r.im)};
	}
}

static void ring(const struct nr_ci *h, const struct nr_ci *z, struct nr_ci *out, int32_t k)
{
	for (unsigned int i = 0; i < 56U; i++, h++, z++) {
		const struct nr_ci p = conj_times(*h, *h, 13U), by = {(int16_t)k, (int16_t)k}, m = times(p, by, 13U);
		const int16_t a = NR_MAX(z->re, sat(-z->re)), b = NR_MAX(z->im, sat(-z->im));

		*out++ = (struct nr_ci){within(sat(m.re - a)), within(sat(m.im - b))};
	}
}

static void flip(int16_t *soft, const uint16_t *bits, uint32_t pairs)
{
	for (; pairs != 0U; pairs--, bits++) {
		for (unsigned int i = 0; i < 16U; i++, soft++) {
			if (*bits >> i & 1U) *soft = sat(-*soft);
		}
	}
}

static void up(const struct nr_ci *x, const int16_t *table, uint32_t *words, uint32_t n)
{
	for (; n != 0U; n--, x += 2) {
		const int16_t *taps = table + 24;

		for (unsigned int v = 0; v < 5U; v++) {
			const unsigned int begin = v > 2U ? 1U : 0U, end = v < 2U ? 4U : 5U;

			for (unsigned int w = 0; w < 4U; w++) {
				int64_t re = table[2U * w], im = table[2U * w + 1U];

				for (unsigned int i = begin; i < end; i++) {
					re += x[i].re * taps[8U * (i - begin) + 2U * w];
					im += x[i].im * taps[8U * (i - begin) + 2U * w + 1U];
				}
				const struct nr_ci y = {sat((int32_t)(re >> 15)), sat((int32_t)(im >> 15))};
				const uint32_t both = (uint16_t)y.re | (uint32_t)(uint16_t)y.im << 16;
				const uint32_t high = (uint32_t)((int32_t)both >> 6);
				const uint32_t *mask = (const uint32_t *)(const void *)&table[8];

				*words++ = (both & mask[w]) | (high & mask[4U + w]);
			}
			taps += 8U * (end - begin);
		}
	}
}

const struct nr_kernels nr_kernels_c = {step1, step2, corr, dots, turn, fft, equal, ring, flip, up};
#ifdef __XTENSA__
const struct nr_kernels *nr_use = &nr_kernels_s3;
#else
const struct nr_kernels *nr_use = &nr_kernels_c;
#endif
