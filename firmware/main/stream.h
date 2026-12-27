/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The radio's words without gaps: esp_sdr's dump engine and its three banks, one after another. */
#ifndef STREAM_H_
#define STREAM_H_

#include <stdbool.h>
#include <stdint.h>

struct stream_user {
	/* The next words come from a new beginning; cycle: the cycle counter at their first. */
	void (*begin)(uint32_t cycle);
	/* The next words, in order. Has to be done well within the time of STREAM_UNIT words. */
	void (*words)(const uint32_t *words, uint32_t count);
	/* After every unit: false ends it. */
	bool (*more)(void);
	/* NULL, or: not 0: ends at this value of the cycle counter, with the words until then. */
	const volatile uint32_t *stop;
};

struct stream_stats {
	uint32_t units;
	uint32_t breaks; /* a switch came too late or a sample is missing: begun again */
	uint32_t why;    /* the last break: 1 the radio stands still, 2 switched late, 3 the bank's start, 4 its end */
	uint32_t when;   /* the last break: units before it */
	uint32_t late;   /* the latest switch, words after its place */
	uint32_t busy;   /* of 1000: the time not spent waiting for the radio */
};

/* Words in one bank before the next: 128 us. */
#define STREAM_UNIT 2048U

/* On the caller's core until more() says false; the radio is tuned already. 0, or -EIO: 10 breaks in a row. */
int stream_run(const struct stream_user *user, struct stream_stats *stats);

#endif
