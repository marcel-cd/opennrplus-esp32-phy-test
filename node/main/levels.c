/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* levels <channel> <ms>, with the node stopped: the channel's level by RSSI measurements; what it hears, by its place in a second. */
#include <stdlib.h>
#include <string.h>

#include <onrp/node_adv.h>
#include <onrp/node_zephyr.h>

#include "levels.h"
#include "link.h"
#include "radio.h"

#define HANDLE 0x4c56U

static uint32_t frames, histogram[128]; /* by dBm */

/* The highest level at every subslot of a second: what repeats every second stands out, weak or not. */
#define SECOND 4800U
static int8_t folded[SECOND] EXT_RAM_BSS_ATTR;

static void folded_print(int middle)
{
	for (unsigned int i = 0; i < SECOND; i++) {
		unsigned int n = 0;
		int most = -128;

		for (; i + n < SECOND && folded[i + n] > middle + 5; n++) most = MAX(most, folded[i + n]);
		if (n < 2U) continue;
		link_printf(" %lu.%lu:%ux%d", (unsigned long)(i * 5U / 24U), (unsigned long)(i * 50U / 24U % 10U), n, most);
		i += n;
	}
	link_printf("\n");
}

static void event(struct onrp_phy *phy, const struct onrp_phy_evt *e, void *user)
{
	(void)phy;
	(void)user;
	if (e->handle != HANDLE) return;
	if (e->type == ONRP_PHY_EVT_OP_DONE) {
		link_printf("%lu frames, result %s; gain %d:", (unsigned long)frames, onrp_phy_result_str(e->result), radio_gain);
		uint32_t all = 0, sum = 0;
		int most = -128, middle = 0;

		for (unsigned int i = 0; i < 128U; i++) all += histogram[i];
		for (unsigned int i = 0; i < 128U; i++) {
			if (sum <= all / 2U && sum + histogram[i] > all / 2U) middle = -(int)i;
			if (histogram[i] != 0U && most == -128) most = -(int)i;
			sum += histogram[i];
		}
		link_printf(" median %d, most %d dBm: %d dB; ms in a second:subslots x dBm:", middle, most, most - middle);
		folded_print(middle);
		return;
	}
	if (e->type != ONRP_PHY_EVT_RSSI) return;
	const uint32_t in = (uint32_t)(e->rssi.start_time / ONRP_PHY_SUBSLOT_TICKS % SECOND);

	for (unsigned int i = 0; i < e->rssi.n; i++) folded[(in + i) % SECOND] = MAX(folded[(in + i) % SECOND], e->rssi.subslot[i]);
	frames++;
	for (unsigned int i = 0; i < e->rssi.n; i++) histogram[MAX(-e->rssi.subslot[i], 0) & 127]++;
}

void levels(const char *args)
{
	char *next;
	const struct onrp_phy_rssi r = {.handle = HANDLE, .carrier = (uint16_t)strtoul(args, &next, 0), .subslots = 48U * (uint32_t)(strtoul(next, NULL, 0) / 10U)};
	struct onrp_phy *phy = onrp_node_radio_tap(event, NULL);

	frames = 0;
	memset(folded, -128, sizeof(folded));
	memset(histogram, 0, sizeof(histogram));
	link_printf("levels on %u: %d\n", r.carrier, onrp_phy_rssi(phy, &r));
}
