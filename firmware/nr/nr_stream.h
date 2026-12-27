/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Reception without gaps: one side puts the radio's words in, the other takes packets out.
 * The two may run on two cores; each side is one task. Between them: a ring of samples whose
 * beginning is there twice, so that any packet lies in one piece.
 */
#ifndef NR_STREAM_H_
#define NR_STREAM_H_

#include "nr.h"

#define NR_STREAM_RUN    (360U * NR_SUBSLOTS_MAX + 32U) /* samples in one piece from any place: the longest packet and a few */
#define NR_STREAM_RING   (NR_STREAM_RUN + 1824U)       /* and 1 ms for a decoder that is late */
#define NR_STREAM_MEMORY (NR_STREAM_RING + NR_STREAM_RUN + 160U)
#define NR_STREAM_WORDS  2048U /* filtered at a time */

struct nr_stream_count {
	uint32_t sync, header, data; /* starts found, headers read, data read */
	uint32_t lost;               /* times the taking side was too slow */
};

/* memory: NR_STREAM_MEMORY samples at a multiple of 16 octets. Both sides at rest. */
void nr_stream_init(struct nr_ci *memory);

/* The putting side. After missing words: nr_stream_break() first. */
void nr_stream_break(void);
void nr_stream_put(const uint32_t *words, size_t count);
/* Samples made so far. */
uint32_t nr_stream_made(void);

/* The taking side: one step. */
enum nr_stream_step {
	NR_STREAM_WAIT,   /* more samples are needed */
	NR_STREAM_AGAIN,  /* went on; call again */
	NR_STREAM_START,  /* a start without a readable header: *p (start, sync, level), *at */
	NR_STREAM_PACKET, /* a header; *len as nr_data() returns it, *at: the number of its first sample */
};
enum nr_stream_step nr_stream_next(uint32_t network_id, struct nr_packet *p, uint8_t *out, int *len, uint32_t *at);
extern struct nr_stream_count nr_stream_count;
/* The taking side: the header of the packet that is arriving, read already; false: none. */
bool nr_stream_arriving(struct nr_packet *p, uint32_t *at);
/* A start is found and its packet not yet taken out; for the putting side, to go on until it is whole. */
bool nr_stream_inside(void);

#endif
