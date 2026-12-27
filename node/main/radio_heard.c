/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The last packets on the air, for the console: radio.h. */
#include <string.h>

#include "link.h"
#include "radio.h"

#define KEPT 60U

static struct {
	uint64_t at;
	int32_t len;
	int16_t dbm;
	uint8_t header[10], header_len, mcs, subslots, halves;
	float sync, cfo;
} last[KEPT] EXT_RAM_BSS_ATTR;
static uint32_t count;
static struct { int16_t dbm; uint8_t sync, mcs, subslots, halves; int32_t after; } child[24]; /* a child's packets to answer */
static uint32_t children;

void radio_heard_decoded(const struct nr_packet *p, int32_t after_us)
{
	child[children++ % 24U] = (__typeof__(child[0])){(int16_t)radio_dbm(p->level), (uint8_t)(100.0f * p->sync), p->mcs, p->subslots, p->halves, after_us};
}

void radio_heard(const struct nr_packet *p, int32_t len, uint64_t at)
{
	__typeof__(last[0]) *l = &last[count % KEPT];

	l->at = at;
	l->len = len;
	l->dbm = (int16_t)radio_dbm(p->level);
	l->sync = p->sync;
	l->cfo = p->cfo;
	l->header_len = len == INT32_MIN ? 0U : p->header_len;
	memcpy(l->header, p->header, sizeof(l->header));
	l->mcs = p->mcs;
	l->subslots = p->subslots;
	l->halves = p->halves;
	count++;
}

void radio_heard_print(void)
{
	for (uint32_t i = children > 24U ? children - 24U : 0U; i < children; i++) {
		const __typeof__(child[0]) *l = &child[i % 24U];

		link_printf("to answer: %d dBm sync %u%%, MCS%u, %u subslots, %u half iterations, decoded after %ld us\n", l->dbm, l->sync, l->mcs, l->subslots,
			    l->halves, (long)l->after);
	}
	for (uint32_t i = count > KEPT ? count - KEPT : 0U; i < count; i++) {
		const __typeof__(last[0]) *l = &last[i % KEPT];
		struct onrp_phy_plcf h = {0};

		link_printf("%lu.%02u ms %d dBm sync %d%% %d Hz: ", (unsigned long)(l->at / 69120U), (unsigned int)(l->at % 69120U / 692U), l->dbm, (int)(100.0f * l->sync),
			    (int)(l->cfo * NR_FS / 6.2831853f));
		if (l->header_len == 0U || onrp_phy_plcf_unpack(l->header_len == 5U ? ONRP_PHY_PLCF_TYPE_1 : ONRP_PHY_PLCF_TYPE_2, l->header, &h) != 0) {
			link_printf("no header\n");
			continue;
		}
		link_printf("type %u format %u, %04x to %04x, MCS%u, %u subslots, %ld octets, %u half iterations\n", h.type, h.format, h.transmitter_id,
			    h.type == ONRP_PHY_PLCF_TYPE_2 ? h.receiver_id : 0U, l->mcs, l->subslots, (long)l->len, l->halves);
	}
}
