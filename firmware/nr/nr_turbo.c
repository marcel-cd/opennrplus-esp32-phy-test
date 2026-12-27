/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* Turbo decoder, max-log-MAP on 16 bit values: TS 103 636-3 6.1.4.2. Value > 0: bit 0. */
#include <string.h>

#include "nr.h"
#include "nr_turbo_kernels.h"

#define FAR (-16000) /* metric of a state that cannot be */

const int16_t nr_turbo_const[KC_N][8] __attribute__((aligned(16))) = {
	[KC_SXB] = {1, -1, -1, 1, 1, -1, -1, 1},
	[KC_SZB] = {1, -1, 1, -1, -1, 1, -1, 1},
	[KC_SXA] = {1, -1, 1, -1, -1, 1, -1, 1},
	[KC_SZA] = {1, 1, -1, -1, -1, -1, 1, 1},
	[KC_ONE_BIT] = {0, -1, 0, -1, -1, 0, -1, 0},
	[KC_START] = {0, FAR, FAR, FAR, FAR, FAR, FAR, FAR},
	[KC_TWO] = {2, 2, 2, 2, 2, 2, 2, 2},
	[KC_THREE] = {3, 3, 3, 3, 3, 3, 3, 3},
	[KC_TOP] = {1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000},
	[KC_BOTTOM] = {-1000, -1000, -1000, -1000, -1000, -1000, -1000, -1000},
	[KC_WEIGHT] = {128, 64, 32, 16, 8, 4, 2, 1},
	[KC_UNIT] = {1, 1, 1, 1, 1, 1, 1, 1},
};

#ifdef __XTENSA__
const struct nr_turbo_kernels *nr_turbo_use = &nr_turbo_s3;
#else
const struct nr_turbo_kernels *nr_turbo_use = &nr_turbo_c;
#endif

static int16_t *beta;     /* 8 a step; between two half iterations a scratch buffer */
static int16_t *ext, *in; /* a priori in the bits' order; input of the running decoder */
static int16_t *llr;
static uint16_t *order;   /* the internal interleaver of order_k */
static unsigned int order_k;

int nr_turbo_init(void *(*alloc)(size_t))
{
	beta = alloc(8U * (NR_K_MAX + 1U) * sizeof(*beta));
	ext = alloc(NR_K_MAX * sizeof(*ext));
	in = alloc(NR_K_MAX * sizeof(*in));
	llr = alloc(NR_K_MAX * sizeof(*llr));
	order = alloc(NR_K_MAX * sizeof(*order));
	return beta && ext && in && llr && order ? 0 : -1;
}

int16_t *nr_turbo_scratch(void) { return beta; }

static void interleaver(const uint16_t *q)
{
	/* pi(i + 1) = pi(i) + f1 + f2 (2 i + 1), all modulo k */
	const uint32_t k = q[0];
	uint32_t pi = 0, step = (q[1] + q[2]) % k;

	for (uint32_t i = 0; i < k; i++) {
		order[i] = (uint16_t)pi;
		pi += step;
		if (pi >= k) pi -= k;
		step = (step + 2U * q[2]) % k;
	}
	order_k = k;
}

const uint16_t *nr_order(unsigned int k)
{
	const uint16_t *q = nr_qpp(k);

	if (q != NULL && order_k != k) interleaver(q);
	return order;
}

/* The metrics after the last bit, from the three tail steps back from state 0. */
static void tail(const int16_t tx[3], const int16_t tz[3], int16_t *b)
{
	/* The one branch of every state here: next state, sign of x (its bit), sign of z (its parity). */
	static const int8_t next[8] = {0, 0, 1, 1, 2, 2, 3, 3}, sx[8] = {1, -1, -1, 1, 1, -1, -1, 1};
	static const int8_t sz[8] = {1, -1, 1, -1, -1, 1, -1, 1};
	int32_t m[8] = {0, FAR, FAR, FAR, FAR, FAR, FAR, FAR}, n[8];

	for (int i = 2; i >= 0; i--) {
		for (int s = 0; s < 8; s++) n[s] = m[next[s]] + sx[s] * tx[i] + sz[s] * tz[i];
		memcpy(m, n, sizeof(m));
	}
	for (int s = 0; s < 8; s++) b[s] = (int16_t)NR_MAX(NR_MIN(m[s] - m[0], 32767), -32768);
}

/* One constituent decoder on in: llr, and the new a priori values in out. */
static void half(const int16_t *z, const int16_t tx[3], const int16_t tz[3], unsigned int k, int16_t *out)
{
	const int16_t *c = nr_turbo_const[0];

	tail(tx, tz, &beta[8U * k]);
	nr_turbo_use->beta(&in[k - 1U], &z[k - 1U], &beta[8U * k], k, c);
	nr_turbo_use->alpha(in, z, beta, k, c);
	nr_turbo_use->llr(beta, in, llr, out, k / 8U, c);
}

static bool crc_right(const uint8_t *o, unsigned int k, unsigned int bits)
{
	const size_t len = k / 8U, body = len - bits / 8U;
	uint32_t want = 0;
	uint8_t any = 0;

	for (size_t i = body; i < len; i++) want = want << 8 | o[i];
	const uint32_t diff = nr_crc(o, body, bits) ^ want;

	for (size_t i = 0; i < len; i++) any |= o[i];
	/* 7.5.2.2, 7.5.2.3: the header's CRC says closed loop and beamforming by a mask */
	return any != 0U && (diff == 0U || (bits == 16U && (diff == 0x5555U || diff == 0xaaaaU)));
}

unsigned int nr_turbo(const int16_t *y, unsigned int k, unsigned int crc_bits, unsigned int most, uint8_t *out)
{
	const unsigned int d = k + 4U, n = k / 8U;
	const int16_t *x = y, *z1 = y + d, *z2 = y + 2U * d, *c = nr_turbo_const[0];
	const int16_t tx1[3] = {x[k], z2[k], z1[k + 1U]}, tz1[3] = {z1[k], x[k + 1U], z2[k + 1U]};
	const int16_t tx2[3] = {x[k + 2U], z2[k + 2U], z1[k + 3U]}, tz2[3] = {z1[k + 2U], x[k + 3U], z2[k + 3U]};
	const uint16_t *q = nr_qpp(k);

	if (q == NULL) return 0;
	memset(ext, 0, k * sizeof(*ext));
	for (unsigned int h = 1; h <= most; h++) {
		if (h & 1U) {
			nr_turbo_use->add(x, ext, in, n, c);
			half(z1, tx1, tz1, k, ext);
			nr_turbo_use->pack(llr, out, n, c);
		} else {
			(void)nr_order(k); /* most packets never come here */
			nr_turbo_use->add(x, ext, llr, n, c);
			for (unsigned int i = 0; i < k; i++) in[i] = llr[order[i]];
			half(z2, tx2, tz2, k, in);
			for (unsigned int i = 0; i < k; i++) {
				const unsigned int j = order[i];

				ext[j] = in[i];
				beta[j] = llr[i];
			}
			nr_turbo_use->pack(beta, out, n, c);
		}
		if (crc_right(out, k, crc_bits)) return h;
	}
	return 0;
}
