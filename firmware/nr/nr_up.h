/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/*
 * The transmit side's samples as the radio takes them: 1.728 to 40 MS/s, I in bits 9:0 and Q in bits
 * 19:10, the channel in the middle. In pieces, so that one can be written while another is played.
 * One packet at a time.
 */
#ifndef NR_UP_H_
#define NR_UP_H_

#include "nr.h"

#define NR_UP_UNIT 20U    /* words are made in multiples of this */
#define NR_UP_HOLE 14U    /* words the radio leaves out between two banks: nothing is sent then */
#define NR_UP_BANK 16380U /* the most words of a bank */
#define NR_UP_LEAD 204.6f /* words before the packet's first sample: the filters' run-in, 5.1 us */

/* Words for n samples, with run-in and run-out; a multiple of NR_UP_UNIT. */
size_t nr_up_words(size_t n);
/* Starts a packet of n samples; x must stay until its last word is made. */
void nr_up_start(const struct nr_ci *x, size_t n);
/* The next count words (a multiple of NR_UP_UNIT; to at a multiple of 16 octets); zeros after the end. */
void nr_up_next(uint32_t *to, size_t count);

/* A whole packet into three banks. A hole between them disturbs the channels beside ours, so each is
 * where the signal is weakest: in a guard interval, where no receiver looks, or in the silence after the
 * packet. Uses nr_scratch(). counts: words of each. 0, or -1: does not fit (more than 5 subslots), too short. */
int nr_up_banks(const struct nr_ci *x, size_t n, uint32_t *const banks[3], size_t counts[3]);

/* The same in parts, for an answer that has to be ready soon after a packet: the banks' borders, then step 1 (to
 * 4 MS/s) in advance, then each bank from it, by any core. */
struct nr_up_plan {
	size_t begin[3];  /* a bank's first word in the packet */
	size_t made[3];   /* words to make, a multiple of NR_UP_UNIT */
	size_t counts[3]; /* words to play */
};
/* Uses nr_scratch(). As nr_up_banks(). */
int nr_up_plan(const struct nr_ci *x, size_t n, struct nr_up_plan *plan);
/* Step 1 for what depends on the samples begin to end - 1 of x[0..n) (0, n: all). Returns out's size; out NULL: only that. */
size_t nr_up_middle(const struct nr_ci *x, size_t n, size_t begin, size_t end, struct nr_ci *out);
/* count words from word on (both multiples of NR_UP_UNIT), from step 1's whole result. Any number of cores at a time. */
void nr_up_from(const struct nr_ci *middle, size_t word, uint32_t *to, size_t count);

#endif
