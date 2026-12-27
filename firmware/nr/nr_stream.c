/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* Reception without gaps: nr_stream.h. Sample numbers go on for ever, modulo 2^32. */
#include <string.h>

#include "nr_stream.h"

#define RING     NR_STREAM_RING
#define RUN      NR_STREAM_RUN
#define BLOCK    (NR_STREAM_WORDS * 54U / 500U + 3U) /* samples of one round */
#define SUBSLOT  360U
#define LOOK     400U /* the fewest samples worth a search */
#define KEEP     160U /* at a search's end: too few for the STF there */
#define PEAK     256U /* after a start: the search has seen its whole peak, and the header is there */
#define AFTER    200U /* from a start without a header to the next search */

struct nr_stream_count nr_stream_count;

static struct nr_ci *ring;
static uint32_t made;            /* by the putting side; samples below it are in the ring */
static uint32_t put_at, take_at; /* places in the ring of made and pos */
static uint32_t pos;             /* the taking side's */
static struct nr_packet found;
static enum { SEARCH, HEADER, DATA } state;

void nr_stream_init(struct nr_ci *memory)
{
	ring = memory;
	made = pos = put_at = take_at = 0;
	state = SEARCH;
	memset(&nr_stream_count, 0, sizeof(nr_stream_count));
	nr_front_reset();
}

void nr_stream_break(void) { nr_front_reset(); }

bool nr_stream_inside(void) { return __atomic_load_n(&state, __ATOMIC_ACQUIRE) != SEARCH; }

bool nr_stream_arriving(struct nr_packet *p, uint32_t *at)
{
	if (state != DATA) return false;
	*p = found;
	*at = pos + (uint32_t)found.start;
	return true;
}

uint32_t nr_stream_made(void) { return __atomic_load_n(&made, __ATOMIC_ACQUIRE); }

void nr_stream_put(const uint32_t *words, size_t count)
{
	while (count != 0U) {
		const size_t part = NR_MIN(count, NR_STREAM_WORDS);

		nr_front_next();
		const uint32_t n = (uint32_t)nr_front(words, part, &ring[put_at], BLOCK), end = put_at + n;

		if (end > RING) memcpy(ring, &ring[RING], (end - RING) * sizeof(*ring));
		if (put_at < RUN) memcpy(&ring[RING + put_at], &ring[put_at], (NR_MIN(end, RUN) - put_at) * sizeof(*ring));
		put_at = end >= RING ? end - RING : end;
		__atomic_store_n(&made, made + n, __ATOMIC_RELEASE);
		words += part;
		count -= part;
	}
}

static void go_on(uint32_t by)
{
	pos += by;
	take_at = (take_at + by) % RING;
}

/* The samples from pos on may be written over by now. */
static bool too_slow(void)
{
	const uint32_t now = nr_stream_made();

	if (now - pos + BLOCK <= RING) return false;
	nr_stream_count.lost++;
	go_on((now - pos) & ~3U);
	state = SEARCH;
	return true;
}

static enum nr_stream_step search(uint32_t have)
{
	const uint32_t n = NR_MIN(have, RUN);

	if (n < LOOK) return NR_STREAM_WAIT;
	const int ret = nr_find(&ring[take_at], n, 0, &found);

	if (too_slow()) return NR_STREAM_AGAIN;
	if (ret != 0) {
		go_on((n - KEEP) & ~3U);
		return NR_STREAM_AGAIN;
	}
	if (found.start + PEAK > n) { /* again with what comes after it */
		go_on((uint32_t)(found.start - 16U) & ~3U);
		return NR_STREAM_AGAIN;
	}
	nr_stream_count.sync++;
	go_on((uint32_t)found.start & ~3U); /* nr_find() wants multiples of 16 octets */
	found.start &= 3U;
	state = HEADER;
	return NR_STREAM_AGAIN;
}

enum nr_stream_step nr_stream_next(uint32_t network_id, struct nr_packet *p, uint8_t *out, int *len, uint32_t *at)
{
	if (too_slow()) return NR_STREAM_AGAIN;
	const uint32_t have = nr_stream_made() - pos;

	if (state == SEARCH) return search(have);
	if (state == HEADER) {
		if (have < found.start + PEAK + 4U) return NR_STREAM_WAIT;
		if (nr_header(&ring[take_at], have, &found) != 0 || found.subslots > NR_SUBSLOTS_MAX) {
			*p = found;
			*at = pos + (uint32_t)found.start;
			go_on(AFTER);
			state = SEARCH;
			return NR_STREAM_START;
		}
		nr_stream_count.header++;
		state = DATA;
	}
	/* to the guard interval; + 4: vectors read on */
	const uint32_t need = (uint32_t)found.start + SUBSLOT * found.subslots - 32U + 4U;

	if (have < need) {
		nr_ahead(&ring[take_at], have, &found);
		return NR_STREAM_WAIT;
	}
	*len = nr_data(&ring[take_at], need, &found, network_id, out);
	/* Right by its CRC is right, however long the turbo decoder took. */
	if (*len <= 0 && too_slow()) return NR_STREAM_AGAIN;
	if (*len > 0) nr_stream_count.data++;
	*p = found;
	*at = pos + (uint32_t)found.start;
	go_on(need & ~3U);
	state = SEARCH;
	return NR_STREAM_PACKET;
}
