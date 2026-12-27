/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/*
 * DECT NR+ receive PHY (TS 103 636-3, mu = 1, beta = 1, one stream): the
 * same code on the chip and in the PC's test, only the inner loops are there twice (nr_kernels.h). Not reentrant.
 *
 *   nr_front_*  16 MS/s words, the channel 4 MHz below the LO  ->  1.728 MS/s
 *   nr_find     the next packet's start, by its synchronisation field
 *   nr_header   the physical control channel (PCC)
 *   nr_data     the physical data channel (PDC)
 */
#ifndef NR_H_
#define NR_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NR_MAX(a, b) ((a) > (b) ? (a) : (b))
#define NR_MIN(a, b) ((a) < (b) ? (a) : (b))
/* The longest packet in subslots; with 5, 38 kB less memory in all. MCS4 with 3 subslots is the largest block then. */
#ifndef NR_SUBSLOTS_MAX
#define NR_SUBSLOTS_MAX 8U
#endif
#define NR_K_MAX     (NR_SUBSLOTS_MAX > 5U ? 2048U : 1760U) /* largest code block, 6.1.3 */
#define NR_SOFT_MAX  4600U /* soft bits of one packet */
#define NR_SYMS_MAX  (5U * NR_SUBSLOTS_MAX)
#define NR_SOFT_TOP  400
#define NR_FS        1728000.0f

struct nr_ci {
	int16_t re, im;
};

struct nr_packet {
	size_t start;      /* sample of the STF's start */
	float cfo;         /* radians a sample */
	float sync;        /* 0..1 */
	float level;       /* effective value of re and im together */
	uint8_t header[10];
	uint8_t header_len; /* 5: type 1, 10: type 2 */
	uint8_t mcs, subslots;
	uint8_t halves;    /* half iterations of the last turbo decoding */
	uint16_t k;        /* its code block, bits */
};

/* Working memory: 0, or -1 without memory. alloc: at multiples of 16 octets; internal RAM on the chip. */
int nr_init(void *(*alloc)(size_t));

void nr_front_reset(void);
/* The same signal goes on, at the beginning of out. */
void nr_front_next(void);
/* Appends to out (at most max in all; at a multiple of 16 octets, as nr_find wants it), in 1/32 of the
 * converter's steps; returns the samples in out. */
size_t nr_front(const uint32_t *words, size_t count, struct nr_ci *out, size_t max);

/* From sample `from` on: 0 and p->start, cfo, sync; -1: no more. */
int nr_find(const struct nr_ci *x, size_t n, size_t from, struct nr_packet *p);
/* 0, or -1: no header with a right CRC. */
int nr_header(const struct nr_ci *x, size_t n, struct nr_packet *p);
/* After nr_header(), while the packet still arrives: does what the n samples allow, so that nr_data()
 * has less to do. x as for nr_header(). May be called any number of times, or not at all. */
void nr_ahead(const struct nr_ci *x, size_t n, const struct nr_packet *p);
/* Once a header. Transport block octets in out (256), or -1: CRC; -2: not whole; -3: not supported.
 * network_id: type 2 packets are scrambled with its upper 24 bits (7.6.6). */
int nr_data(const struct nr_ci *x, size_t n, struct nr_packet *p, uint32_t network_id, uint8_t *out);

/* Time per stage, when nr_clock is set (a cycle counter): added up until cleared. */
enum nr_stage { NR_T_FFT, NR_T_CHANNEL, NR_T_SOFT, NR_T_SCRAMBLE, NR_T_UNMATCH, NR_T_TURBO, NR_T_COUNT };
extern uint32_t (*nr_clock)(void);
extern uint32_t nr_times[NR_T_COUNT];

/* nr_packet.c: what follows from a packet's MCS and length; false: not supported. */
struct nr_layout {
	unsigned int syms, pilots, bps, e, k; /* symbols with data, bits a subcarrier, bits sent, code block */
};
bool nr_layout(unsigned int mcs, unsigned int subslots, struct nr_layout *l);
/* 6 * (NR_K_MAX + 4) octets at a multiple of 16, free outside nr_header() and nr_data(). */
void *nr_scratch(void);
#define NR_PCC_BITS 196U
#define NR_PCC_INIT 0x44454354U /* 7.5.4 */

/* nr_code.c */
/* The scrambling sequence, lowest bit first; until the next call. */
const uint16_t *nr_gold(uint32_t init, size_t n);
uint32_t nr_crc(const uint8_t *bytes, size_t len, unsigned int bits); /* 16 or 24 (24A) */
void nr_descramble(int16_t *soft, size_t n, uint32_t init);
/* soft (sent order) back into the three streams of k + 4: out[3 * (k + 4)]. */
void nr_unmatch(const int16_t *soft, size_t e, unsigned int k, int16_t *out);
const uint16_t *nr_qpp(unsigned int k); /* {k, f1, f2} or NULL */

/* nr_turbo.c: decodes to bytes; crc_bits 16 or 24. Half iterations used, 0: CRC never right. */
int nr_turbo_init(void *(*alloc)(size_t));
/* 8 * (NR_K_MAX + 1) values, free for others until the next nr_turbo(). */
int16_t *nr_turbo_scratch(void);
/* The internal interleaver for k (one that nr_qpp() knows). */
const uint16_t *nr_order(unsigned int k);
unsigned int nr_turbo(const int16_t *streams, unsigned int k, unsigned int crc_bits, unsigned int most, uint8_t *out);

#endif
