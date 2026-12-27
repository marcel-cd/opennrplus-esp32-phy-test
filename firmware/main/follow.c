/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* follow: a router's beacons as a child follows them. From each one, the time of the next by this chip's clock; the
 * receiver is on only around it. Prints how far off each prediction was. */
#include <errno.h>

#include "link.h"
#include "listen.h"
#include "sdr_os.h"
#include "take.h"

#define PERIOD 240000000LL /* cycles: a Cluster Beacon every second */
#define EARLY  36000LL     /* cycles before the expected beacon: 150 us */
#define LOST   8U          /* beacons missed in a row */

static uint16_t from; /* the router's short ID; 0: any */

static uint16_t sender(const struct taken *t) { return (uint16_t)(t->p.header[2] << 8 | t->p.header[3]); }

/* Beacons have a type 1 header. */
static bool beacon(const struct taken *t) { return t->p.header_len == 5U && (from == 0U || sender(t) == from); }

int follow_run(uint32_t channel, uint32_t seconds, uint32_t network_id)
{
	const int64_t end = sdr_uptime_ms() + (int64_t)seconds * 1000;
	static struct taken t;
	struct clock c;
	uint32_t missed = 0;
	bool found = false;

	if (listen_memory() == NULL) return -ENOMEM;
	const int ret = listen_tune(channel);

	if (ret != 0) return ret;
	from = 0;
	for (uint32_t i = 1; !found && sdr_uptime_ms() < end && !link_pending(); i++) {
		found = take(0, TAKE_LONG, network_id, beacon, &t) == NULL;
		if (i % 64U == 0U) sdr_sleep_ms(1); /* the idle task of this core */
	}
	if (!found) {
		listen_untune();
		return -ETIMEDOUT;
	}
	from = sender(&t);
	const int64_t first = t.at;

	link_printf("first beacon from %04x\n", from);
	clock_start(&c, t.at, PERIOD);
	while (sdr_uptime_ms() < end && !link_pending() && c.row < LOST) {
		clock_sleep(c.next - EARLY);
		const bool late = (int64_t)sdr_cycles64() > c.next - EARLY;
		const char *miss = take(c.next - EARLY, TAKE_SHORT, network_id, beacon, &t);

		if (miss != NULL) {
			missed++;
			clock_missed(&c);
			link_printf("missed: %s%s\n", miss, late ? ", late" : "");
			continue;
		}
		const long long ppb = c.ppb, error = clock_heard(&c, t.at);

		link_printf("beacon %lld error %lld ppb %lld frequency %ld level %d\n", (long long)(t.at - first), error, ppb,
			    (long)(t.p.cfo * (1728000.0f / 6.2831853f)), (int)t.p.level);
	}
	listen_untune();
	link_printf("%lu heard, %lu missed\n", (unsigned long)c.heard, (unsigned long)missed);
	return 0;
}
