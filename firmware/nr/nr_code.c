/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* CRC, scrambling, rate matching: TS 103 636-3 6.1.2, 6.2, 6.1.5. */
#include <string.h>

#include "nr.h"
#include "nr_kernels.h"
#include "nr_tables.h"

uint32_t nr_crc(const uint8_t *bytes, size_t len, unsigned int bits)
{
	static uint32_t table[2][256];
	const unsigned int which = bits == 24U;
	const uint32_t poly = which ? 0x864cfb00U : 0x10210000U; /* left aligned */
	uint32_t *t = table[which], reg = 0;

	if (t[1] == 0U) {
		for (uint32_t b = 0; b < 256U; b++) {
			uint32_t v = b << 24;

			for (int i = 0; i < 8; i++) v = (v << 1) ^ ((v & 0x80000000U) ? poly : 0U);
			t[b] = v;
		}
	}
	for (size_t i = 0; i < len; i++) reg = (reg << 8) ^ t[(reg >> 24) ^ bytes[i]];
	return reg >> (32U - bits);
}

/* 28 steps of both registers at once: the feedback reaches 28 bits back. */
static inline uint32_t gold1(uint32_t x) { return (x >> 28) | ((((x >> 3) ^ x) & 0xfffffffU) << 3); }
static inline uint32_t gold2(uint32_t x)
{
	return (x >> 28) | ((((x >> 3) ^ (x >> 2) ^ (x >> 1) ^ x) & 0xfffffffU) << 3);
}

const uint16_t *nr_gold(uint32_t init, size_t n)
{
	/* The state after the 1600 steps that are not sent, for the last few inits. */
	static struct { uint32_t init, x1, x2; } seen[4];
	static unsigned int next;
	uint32_t x1 = 0, x2 = 0;

	for (unsigned int i = 0; i < 4U; i++) {
		if (seen[i].x1 != 0U && seen[i].init == init) x1 = seen[i].x1, x2 = seen[i].x2;
	}
	if (x1 == 0U) {
		x1 = 1U;
		x2 = init & 0x7fffffffU;
		for (int i = 0; i < 1600; i++) {
			x1 = (x1 >> 1) | (((x1 >> 3 ^ x1) & 1U) << 30);
			x2 = (x2 >> 1) | (((x2 >> 3 ^ x2 >> 2 ^ x2 >> 1 ^ x2) & 1U) << 30);
		}
		seen[next].init = init, seen[next].x1 = x1, seen[next].x2 = x2;
		next = (next + 1U) % 4U;
	}
	static uint16_t bits[NR_SOFT_MAX / 16U + 8U];
	uint8_t *at = (uint8_t *)bits;

	for (size_t have = 0; have < n; have += 56U, at += 7) {
		uint64_t c = x1 ^ x2;

		c &= 0xfffffffU;
		x1 = gold1(x1);
		x2 = gold2(x2);
		c |= (uint64_t)((x1 ^ x2) & 0xfffffffU) << 28;
		x1 = gold1(x1);
		x2 = gold2(x2);
		memcpy(at, &c, sizeof(c)); /* 7 octets count */
	}
	return bits;
}

void nr_descramble(int16_t *soft, size_t n, uint32_t init)
{
	nr_use->flip(soft, nr_gold(init, n), (uint32_t)(n + 15U) / 16U);
}

const uint16_t *nr_qpp(unsigned int k)
{
	for (size_t i = 0; i < sizeof(nr_qpp_table) / sizeof(nr_qpp_table[0]); i += 3U) {
		if (nr_qpp_table[i] == k) return &nr_qpp_table[i];
	}
	return NULL;
}

/* Once around the circular buffer, from column col on; add: the places have a value already.
 * Column by column through the sub-block interleaver. The first row's first `pad` places and,
 * in the second parity (one place further), the last row are special. */
static inline const int16_t *around(const int16_t *soft, const int16_t *end, int d, int col, bool add, int16_t *out)
{
	const int rows = (d + 31) / 32, pad = 32 * rows - d;

#define PUT(to) do { int16_t *const at = (to); *at = (int16_t)(add ? *at + *soft : *soft); soft++; } while (0)
	for (; col < 32; col++) { /* systematic part */
		const int c = nr_perm[col], skip = c < pad;
		int16_t *to = &out[c + 32 * skip - pad];

		for (ptrdiff_t n = NR_MIN(rows - skip, end - soft); n > 0; n--, to += 32) PUT(to);
	}
	for (col = 0; col < 32; col++) { /* both parities, alternating */
		const int c = nr_perm[col];
		int16_t *z1 = &out[d + c - pad], *z2 = &out[2 * d + c + 1 - pad];
		ptrdiff_t n = NR_MIN(rows - 2, (end - soft - 2) / 2);

		if (c >= pad && soft < end) PUT(z1);
		if (c + 1 >= pad && soft < end) PUT(z2);
		for (int row = 1; row < rows; row++) {
			for (; n > 0; n--, row++) {
				PUT(z1 += 32);
				PUT(z2 += 32);
			}
			if (row >= rows) break;
			if (soft < end) PUT(z1 += 32);
			z2 = c == 31 && row == rows - 1 ? &out[2 * d - pad] : z2 + 32;
			if ((c != 31 || row != rows - 1 || pad == 0) && soft < end) PUT(z2);
		}
	}
	return soft;
#undef PUT
}

void nr_unmatch(const int16_t *soft, size_t e, unsigned int k, int16_t *out)
{
	const int16_t *const end = soft + e;
	const int d = (int)k + 4;

	memset(out, 0, 3U * (size_t)d * sizeof(out[0]));
	soft = around(soft, end, d, 2, false, out); /* rv 0: the circular buffer starts at column 2 */
	while (soft < end) soft = around(soft, end, d, 0, true, out);
}
