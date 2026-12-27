/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* The transmit side's packet: TS 103 636-3 5.2, 6.3, 7.5, 7.6. */
#include <string.h>

#include "nr_build.h"
#include "nr_encode.h"
#include "nr_kernels.h"
#include "nr_tables.h"

#define CELLS 56U
/* A subcarrier's effective value: the transform gives sqrt(56) / 4 times that. */
#define CELL  (NR_BUILD_LEVEL * 4.0f / 7.4833148f)

uint32_t nr_build_times[NR_B_COUNT];
static uint32_t marked;

static void part(enum nr_build_part p)
{
	const uint32_t t = nr_clock != NULL ? nr_clock() : 0U;

	if (p != NR_B_COUNT) nr_build_times[p] += t - marked;
	marked = t;
}

size_t nr_octets(unsigned int mcs, unsigned int subslots)
{
	struct nr_layout l;

	return nr_layout(mcs, subslots, &l) ? l.k / 8U - 3U : 0U;
}

/* len octets of `from` in a block of k bits with its CRC, coded into e scrambled bits. */
static uint8_t *code(const uint8_t *from, size_t len, unsigned int k, unsigned int crc_bits, unsigned int rv, size_t e,
		     uint32_t init)
{
	static uint8_t block[NR_K_MAX / 8U];
	uint8_t *streams = (uint8_t *)nr_scratch(), *bits = streams + 3U * (k + 4U);
	const size_t body = (k - crc_bits) / 8U;

	memcpy(block, from, len);
	memset(block + len, 0, body - len);
	uint32_t crc = nr_crc(block, body, crc_bits) << (32U - crc_bits);

	for (size_t i = body; i < k / 8U; i++, crc <<= 8) block[i] = (uint8_t)(crc >> 24);
	nr_encode(block, k, streams);
	part(NR_B_CODE);
	nr_match(streams, k, rv, bits, e);
	nr_scramble(bits, e, init);
	part(NR_B_MATCH);
	return bits;
}

/* The next cell: bps bits from *bits on (6.3.2 to 6.3.4). */
static inline struct nr_ci cell(const uint8_t **bits, unsigned int bps)
{
	static const int16_t one = (int16_t)(CELL * 0.70710678f), in = (int16_t)(CELL * 0.31622777f), out = (int16_t)(3 * in);
	const uint8_t *b = *bits;

	*bits += bps;
	if (bps == 1U) return (struct nr_ci){b[0] ? -one : one, b[0] ? -one : one};
	if (bps == 2U) return (struct nr_ci){b[0] ? -one : one, b[1] ? -one : one};
	const int16_t re = b[2] ? out : in, im = b[3] ? out : in;

	return (struct nr_ci){b[0] ? (int16_t)-re : re, b[1] ? (int16_t)-im : im};
}

/* Symbol sym (0: symbol 1) with its cyclic prefix at out; returns the bits after its own. */
static const uint8_t *symbol(unsigned int sym, const uint8_t *bits, unsigned int bps, struct nr_ci *out)
{
	static struct nr_ci t[64] __attribute__((aligned(16)));
	const unsigned int pilot = sym % 5U == 0U ? sym / 5U % 2U * 2U : 7U; /* 7: none */

	/* The inverse transform is the forward one with the frequencies the other way round:
	 * subcarriers -28..-1 at 28..1, 1..28 at 63..36. */
	memset(t, 0, sizeof(t));
	for (unsigned int i = 0; i < CELLS; i++) {
		struct nr_ci *to = &t[i < CELLS / 2U ? 28U - i : 91U - i];

		if (i % 4U == pilot) *to = (struct nr_ci){(int16_t)(nr_drs[i / 4U] * (int)CELL), 0};
		else *to = cell(&bits, bps);
	}
	nr_use->fft(t, out + 8, nr_fft_table);
	memcpy(out, out + 64, 8U * sizeof(*out));
	return bits;
}

void nr_build_header(const struct nr_build *b, struct nr_ci *out)
{
	const uint8_t *bits = code(b->header, b->header_len, 8U * b->header_len + 16U, 16U, 0U, NR_PCC_BITS, NR_PCC_INIT);

	bits = symbol(0U, bits, 2U, out + NR_BUILD_HEADER);
	(void)symbol(1U, bits, 2U, out + NR_BUILD_HEADER + 72);
}

size_t nr_build(const struct nr_build *b, struct nr_ci *out)
{
	struct nr_layout l;

	if (!nr_layout(b->mcs, b->subslots, &l) || b->len > l.k / 8U - 3U || b->rv > 3U) return 0;
	if (b->header_len != 5U && b->header_len != 10U) return 0;
	part(NR_B_COUNT);
	for (unsigned int i = 0; i < 112U; i++) { /* the STF has the symbols' power */
		out[i].re = (int16_t)(nr_stf[2U * i] * (int)(NR_BUILD_LEVEL / NR_STF_RMS * 32768.0f) >> 15);
		out[i].im = (int16_t)(nr_stf[2U * i + 1U] * (int)(NR_BUILD_LEVEL / NR_STF_RMS * 32768.0f) >> 15);
	}
	struct nr_ci *to = out + NR_BUILD_DATA;

	part(NR_B_SYMBOLS);
	nr_build_header(b, out);
	part(NR_B_SYMBOLS);
	const uint8_t *bits = code(b->data, b->len, l.k, 24U, b->rv, l.e, b->header_len == 5U ? b->header[1] : b->network_id >> 8);
	for (unsigned int s = 2; s < l.syms; s++, to += 72) bits = symbol(s, bits, l.bps, to);
	part(NR_B_SYMBOLS);
	return (size_t)(to - out);
}
