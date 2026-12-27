/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* Turbo encoder and rate matching of the transmit side: TS 103 636-3 6.1.4.2, 6.1.5. A bit is an octet. */
#include <string.h>

#include "nr_encode.h"
#include "nr_tables.h"

/* Four bits as four octets, the first one lowest; bit 3 of the index is the first. */
static uint32_t spread[16];
/* Four steps of the encoder from a state: the state after them, and the four parity bits. */
static struct { uint8_t state, parity; } steps[8][16];

/* One step; state = d1 d2 d3 (d1: bit 2). Feedback 1 + D2 + D3, parity 1 + D + D3. */
static unsigned int step(unsigned int *s, unsigned int bit)
{
	const unsigned int fb = bit ^ (*s >> 1 & 1U) ^ (*s & 1U), parity = fb ^ (*s >> 2) ^ (*s & 1U);

	*s = fb << 2 | *s >> 1;
	return parity;
}

static void tables(void)
{
	for (unsigned int v = 0; v < 16U; v++) {
		spread[v] = (v >> 3 & 1U) | (v >> 2 & 1U) << 8 | (v >> 1 & 1U) << 16 | (v & 1U) << 24;
		for (unsigned int s = 0; s < 8U; s++) {
			unsigned int state = s, parity = 0;

			for (int i = 3; i >= 0; i--) parity = parity << 1 | step(&state, v >> i & 1U);
			steps[s][v].state = (uint8_t)state;
			steps[s][v].parity = (uint8_t)parity;
		}
	}
}

/* The three steps back to state 0: their bits and parities. */
static void end(unsigned int s, uint8_t x[3], uint8_t z[3])
{
	for (unsigned int i = 0; i < 3U; i++) {
		x[i] = (uint8_t)((s >> 1 ^ s) & 1U);
		z[i] = (uint8_t)step(&s, x[i]);
	}
}

void nr_encode(const uint8_t *in, unsigned int k, uint8_t *d)
{
	const uint16_t *order = nr_order(k);
	uint8_t *d1 = d + k + 4U, *d2 = d1 + k + 4U, xa[3], za[3], xb[3], zb[3];
	uint32_t *bits = (uint32_t *)(void *)d, *z1 = (uint32_t *)(void *)d1, *z2 = (uint32_t *)(void *)d2;
	unsigned int s = 0;

	if (spread[1] == 0U) tables();
	for (unsigned int i = 0; i < k / 4U; i++) { /* k is a multiple of 8: words are aligned */
		const unsigned int v = i % 2U ? in[i / 2U] & 15U : in[i / 2U] >> 4;

		bits[i] = spread[v];
		z1[i] = spread[steps[s][v].parity];
		s = steps[s][v].state;
	}
	end(s, xa, za);
	s = 0;
	for (unsigned int i = 0; i < k / 4U; i++, order += 4) {
		const unsigned int v = (unsigned int)d[order[0]] << 3 | (unsigned int)d[order[1]] << 2 |
				       (unsigned int)d[order[2]] << 1 | d[order[3]];

		z2[i] = spread[steps[s][v].parity];
		s = steps[s][v].state;
	}
	end(s, xb, zb);
	const uint8_t tails[3][4] = {{xa[0], za[1], xb[0], zb[1]}, {za[0], xa[2], zb[0], xb[2]}, {xa[1], za[2], xb[1], zb[2]}};

	memcpy(d + k, tails[0], 4);
	memcpy(d1 + k, tails[1], 4);
	memcpy(d2 + k, tails[2], 4);
}

/* As nr_unmatch(), the other way: column by column through the sub-block interleaver. */
void nr_match(const uint8_t *d, unsigned int k, unsigned int rv, uint8_t *to, size_t e)
{
	const int n = (int)k + 4, rows = (n + 31) / 32, pad = 32 * rows - n;
	const uint8_t *const last = to + e;
	int col = 24 * (int)rv + 2; /* of 96: 32 systematic ones, then 32 pairs of the two parities */

	while (to < last) {
		for (; col < 32; col++) {
			const int c = nr_perm[col], skip = c < pad;
			const uint8_t *from = &d[c + 32 * skip - pad];

			for (ptrdiff_t m = NR_MIN(rows - skip, last - to); m > 0; m--, from += 32) *to++ = *from;
		}
		for (int pair = (col - 32) / 2; pair < 32; pair++) {
			const int c = nr_perm[pair];
			const uint8_t *z1 = &d[n + c - pad], *z2 = &d[2 * n + c + 1 - pad];

			for (int row = 0; row < rows; row++, z1 += 32, z2 += 32) {
				const bool wraps = c == 31 && row == rows - 1; /* the second parity is one place on */

				if ((row > 0 || c >= pad) && to < last) *to++ = *z1;
				if (wraps ? pad == 0 : row > 0 || c + 1 >= pad) {
					if (to < last) *to++ = wraps ? d[2 * n] : *z2;
				}
			}
		}
		col = 0;
	}
}

void nr_scramble(uint8_t *bits, size_t n, uint32_t init)
{
	const uint8_t *c = (const uint8_t *)nr_gold(init, n);
	uint32_t *w = (uint32_t *)(void *)bits;

	/* The sequence comes lowest bit first; the bits' octets too. */
	for (size_t i = 0; i < (n + 7U) / 8U; i++, w += 2) {
		const uint32_t v = c[i];

		w[0] ^= (v & 1U) | (v & 2U) << 7 | (v & 4U) << 14 | (v & 8U) << 21;
		w[1] ^= (v >> 4 & 1U) | (v >> 4 & 2U) << 7 | (v >> 4 & 4U) << 14 | (v >> 4 & 8U) << 21;
	}
}
