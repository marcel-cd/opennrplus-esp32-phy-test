/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* Symbols, channel, soft bits; the header and the data of a packet: TS 103 636-3 5.2, 6.3, 7.5, 7.6. */
#include <math.h>
#include <string.h>

#include "nr.h"
#include "nr_kernels.h"
#include "nr_tables.h"

#define CELLS     56U
#define SOFT_MEAN 48.0f
#define INTO_FFT  1120.0f /* effective value before it: about 2400 a subcarrier after it */
#define VEC       __attribute__((aligned(16)))

uint32_t (*nr_clock)(void);
uint32_t nr_times[NR_T_COUNT];

/* The time since the last mark goes to a stage. */
static uint32_t marked;
static uint32_t now(void) { return nr_clock != NULL ? nr_clock() : 0U; }
static void stage(enum nr_stage s)
{
	const uint32_t t = now();

	nr_times[s] += t - marked;
	marked = t;
}

static struct nr_ci (*grid)[CELLS];  /* received subcarriers by symbol (index 0: symbol 1) */
static unsigned int grid_n;          /* symbols in grid, of the packet of the last nr_header() */
static struct nr_ci (*chan)[CELLS];  /* the channel at every pilot symbol, times gain; the last one twice */
static float gain;                   /* makes y conj(chan) >> 15 a soft bit; set by the header */
static struct nr_ci ramp[64] VEC;    /* takes out the frequency error within a symbol, and sets the level */
static uint32_t ramp_shift;
static int16_t *soft;                /* in the turbo decoder's scratch buffer */
static unsigned int chan_n, soft_n;  /* of this packet: pilot symbols in chan, symbols in soft */
static int16_t *soft_at;             /* the next one's place */
static int16_t *streams;

int nr_init(void *(*alloc)(size_t))
{
	if (nr_turbo_init(alloc) != 0) return -1; /* the largest first: the heap is in pieces */
	grid = alloc((NR_SYMS_MAX - 1U) * sizeof(*grid));
	streams = alloc(3U * (NR_K_MAX + 4U) * sizeof(*streams));
	chan = alloc((NR_SYMS_MAX / 5U + 2U) * sizeof(*chan));
	soft = nr_turbo_scratch();
	return grid && chan && streams ? 0 : -1;
}

void *nr_scratch(void) { return streams; }

static void set_ramp(const struct nr_packet *p)
{
	const float c = cosf(p->cfo), s = sinf(p->cfo);
	float re = INTO_FFT / NR_MAX(p->level, 1.0f), im = 0.0f;

	for (ramp_shift = 0; re < 16000.0f; ramp_shift++) re *= 2.0f;
	for (unsigned int i = 0; i < 64U; i++) {
		const float t = re * c + im * s;

		ramp[i] = (struct nr_ci){(int16_t)re, (int16_t)im};
		im = im * c - re * s;
		re = t;
	}
}

/* Symbols 1..last of the packet into grid. */
static void spectra(const struct nr_ci *x, const struct nr_packet *p, unsigned int last)
{
	static struct nr_ci t[64] VEC, f[68] VEC; /* f + 4: vectors read on */

	for (; grid_n < last; grid_n++) {
		const unsigned int off = 112U + 72U * grid_n + 8U - NR_EARLY;
		const float angle = p->cfo * (float)off;
		const struct nr_ci v = {(int16_t)(32767.0f * cosf(angle)), (int16_t)(-32767.0f * sinf(angle))};
		const struct nr_ci by[4] VEC = {v, v, v, v};

		nr_use->turn(&x[p->start + off], ramp, t, 16U, ramp_shift, 16U);
		nr_use->fft(t, f, nr_fft_table);
		nr_use->turn(&f[36], by, &grid[grid_n][0], CELLS / 8U, 15U, 0U);
		nr_use->turn(&f[1], by, &grid[grid_n][CELLS / 2U], CELLS / 8U, 15U, 0U);
	}
}

/* The channel at a pilot symbol; the first one sets the gain: a soft bit is about the channel's
 * power, its mean becomes SOFT_MEAN. */
static void channel(unsigned int which)
{
	static int16_t pilots[64] VEC;
	static int32_t sums[CELLS][2];
	const unsigned int first = which % 2U * 2U;

	for (unsigned int i = 0; i < CELLS / 4U; i++) {
		const struct nr_ci v = grid[5U * which][4U * i + first];

		pilots[2U * i] = v.re;
		pilots[2U * i + 1U] = v.im;
		pilots[32U + 2U * i] = v.im;
		pilots[33U + 2U * i] = (int16_t)-v.re;
	}
	nr_use->dots(first ? nr_smooth2 : nr_smooth0, 64U, pilots, 4U, sums, CELLS);
	if (which == 0U) {
		float power = 1.0f;

		for (unsigned int i = 0; i < CELLS; i++) {
			const float re = (float)sums[i][0], im = (float)sums[i][1];

			power += re * re + im * im;
		}
		gain = NR_MIN(SOFT_MEAN * 1.4142135f * 32768.0f * (float)CELLS / power, 1.0f);
	}
	const int32_t by = (int32_t)(gain * 32767.0f);

	for (unsigned int i = 0; i < CELLS; i++) {
		const int32_t re = NR_MAX(NR_MIN(sums[i][0], 32767), -32767), im = NR_MAX(NR_MIN(sums[i][1], 32767), -32767);

		chan[which][i] = (struct nr_ci){(int16_t)((re * by) >> 15), (int16_t)((im * by) >> 15)};
	}
}

/* Soft bits of the data cells of one symbol (0: symbol 1); returns the next place. */
static int16_t *soften(unsigned int sym, unsigned int pilots, unsigned int bps, int16_t *out)
{
	static struct nr_ci h[CELLS] VEC, z[CELLS] VEC, second[CELLS] VEC;
	const unsigned int a = NR_MIN(sym / 5U, pilots - 1U);
	const bool between = a + 1U < pilots;
	/* 7: no cell of the four holds a pilot */
	const unsigned int pilot = sym % 5U == 0U ? sym / 5U % 2U * 2U : 7U;

	nr_use->equal(grid[sym], chan[a], h, z, between ? (int32_t)(sym - 5U * a) * 32768 / 5 : 0);
	if (bps == 4U) { /* 16-QAM: the middle between the two rings */
		nr_use->ring(h, z, second, (int32_t)NR_MIN(0.63245553f / gain * 2048.0f, 32767.0f));
	}
	for (unsigned int i = 0; i < CELLS; i++) {
		if (i % 4U == pilot) continue;
		if (bps == 1U) {
			*out++ = (int16_t)(z[i].re + z[i].im);
			continue;
		}
		*out++ = z[i].re; /* not memcpy: the chip's compiler makes a call of it */
		*out++ = z[i].im;
		if (bps == 4U) {
			*out++ = second[i].re;
			*out++ = second[i].im;
		}
	}
	return out;
}

int nr_header(const struct nr_ci *x, size_t n, struct nr_packet *p)
{
	int16_t sent[NR_PCC_BITS];

	if (p->start + 112U + 2U * 72U > n) return -1;
	grid_n = 0;
	marked = now();
	set_ramp(p);
	spectra(x, p, 2U);
	stage(NR_T_FFT);
	channel(0U);
	stage(NR_T_CHANNEL);
	(void)soften(1U, 1U, 2U, soften(0U, 1U, 2U, soft));
	stage(NR_T_SOFT);
	nr_descramble(soft, NR_PCC_BITS, NR_PCC_INIT);
	stage(NR_T_SCRAMBLE);
	/* nr_turbo() writes over soft. */
	memcpy(sent, soft, sizeof(sent));
	/* 7.5.1: the size is not announced, the CRC tells it. A clean one needs one half
	 * iteration: both sizes get that first. */
	for (unsigned int turn = 0; turn < 4U; turn++) {
		const unsigned int len = turn & 1U ? 10U : 5U, k = 8U * len + 16U;
		uint8_t out[12];

		nr_unmatch(sent, NR_PCC_BITS, k, streams);
		stage(NR_T_UNMATCH);
		p->halves = (uint8_t)nr_turbo(streams, k, 16U, turn < 2U ? 1U : 8U, out);
		stage(NR_T_TURBO);
		p->k = (uint16_t)k;
		if (p->halves == 0U) continue;
		memcpy(p->header, out, len);
		p->header_len = (uint8_t)len;
		/* TS 103 636-4 6.2.1 */
		p->subslots = (uint8_t)(((out[0] & 15U) + 1U) << (out[0] >> 4 & 1U));
		p->mcs = out[4] & (len == 5U ? 7U : 15U);
		chan_n = 1U; /* the data goes on where the header ended */
		soft_n = 2U;
		soft_at = soft;
		return 0;
	}
	return -1;
}

bool nr_layout(unsigned int mcs, unsigned int subslots, struct nr_layout *l)
{
	static const uint8_t bits[5] = {1, 2, 2, 4, 4}, quarters[5] = {2, 2, 3, 2, 3};

	if (mcs > 4U || subslots == 0U || 5U * subslots - 2U >= NR_SYMS_MAX) return false;
	l->syms = 5U * subslots - 2U; /* DF, 5.2.5 */
	l->pilots = (l->syms + 4U) / 5U;
	l->bps = bits[mcs];
	l->e = (l->syms * CELLS - 14U * l->pilots - 98U) * l->bps;
	const unsigned int raw = l->e * quarters[mcs] / 4U; /* 5.3 */
	const unsigned int m = raw <= 512U ? 8U : raw <= 1024U ? 16U : raw <= 2048U ? 32U : 64U;

	l->k = raw / m * m;
	return l->k >= 40U && l->k <= NR_K_MAX && l->e <= NR_SOFT_MAX;
}

/* What the first n samples allow: spectra, channel, soft bits. */
static void ahead(const struct nr_ci *x, size_t n, const struct nr_packet *p, const struct nr_layout *l)
{
	const size_t before = p->start + 112U + 4U; /* 4: vectors read on */
	const unsigned int have = n < before ? 0U : (unsigned int)NR_MIN((n - before) / 72U, l->syms);

	marked = now();
	spectra(x, p, have);
	stage(NR_T_FFT);
	while (chan_n < l->pilots && 5U * chan_n < have) channel(chan_n++);
	stage(NR_T_CHANNEL);
	/* A symbol waits for the pilots after it, if there are any. */
	while (soft_n < have && NR_MIN(soft_n / 5U + 2U, l->pilots) <= chan_n) {
		soft_at = soften(soft_n++, l->pilots, l->bps, soft_at);
	}
	stage(NR_T_SOFT);
}

void nr_ahead(const struct nr_ci *x, size_t n, const struct nr_packet *p)
{
	struct nr_layout l;

	if (nr_layout(p->mcs, p->subslots, &l)) ahead(x, n, p, &l);
}

int nr_data(const struct nr_ci *x, size_t n, struct nr_packet *p, uint32_t network_id, uint8_t *out)
{
	struct nr_layout l;

	if (!nr_layout(p->mcs, p->subslots, &l)) return -3;
	if (p->start + 112U + 72U * l.syms > n) return -2;
	ahead(x, n + 4U, p, &l);
	nr_descramble(soft, l.e, p->header_len == 5U ? p->header[1] : network_id >> 8);
	stage(NR_T_SCRAMBLE);
	nr_unmatch(soft, l.e, l.k, streams);
	stage(NR_T_UNMATCH);
	p->k = (uint16_t)l.k;
	p->halves = (uint8_t)nr_turbo(streams, l.k, 24U, 12U, out);
	stage(NR_T_TURBO);
	return p->halves != 0U ? (int)(l.k / 8U) - 3 : -1;
}
