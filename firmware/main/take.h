/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* One packet from one capture, with its time. */
#ifndef TAKE_H_
#define TAKE_H_

#include <stdbool.h>
#include <stdint.h>

#include "nr.h"

#define TAKE_LONG  46080U /* words: 2.88 ms */
#define TAKE_SHORT 15360U /* 0.96 ms: one bank */

struct taken {
	int64_t at; /* the cycle of its first sample, and the filter's constant delay */
	struct nr_packet p;
	int len;
	uint8_t data[256];
};

/* From cycle `at` on (0: now), the first packet in `words` that `want` takes, with right data: NULL; or what was
 * missing. want: once with the header alone (len 0), once with the data. After listen_memory(). */
const char *take(int64_t at, uint32_t words, uint32_t network_id, bool (*want)(const struct taken *t), struct taken *t);

/* A sender's clock, followed by its beacons. In cycles of this chip. */
struct clock {
	int64_t next, period; /* the next beacon, and the time between two, by the sender's clock */
	int64_t ppb;          /* how much longer that is here */
	uint32_t heard, row;  /* beacons; missed in a row */
};

/* A length by the sender's clock, in cycles here. */
int64_t clock_here(const struct clock *c, int64_t cycles);
void clock_start(struct clock *c, int64_t at, int64_t period);
/* A beacon came at `at`: how far off c->next was. Then c->next is the next one's. */
int64_t clock_heard(struct clock *c, int64_t at);
void clock_missed(struct clock *c);
/* Until 5 ms before a cycle. */
void clock_sleep(int64_t until);

#endif
