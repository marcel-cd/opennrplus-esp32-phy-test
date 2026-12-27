/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* A router's answer 6 subslots after a child's packet: radio.h. The MAC hands it out when the packet's header is read
 * (<onrp/phy/harq.h>), too late to build it. But it prepared the PDU long before: that one is built ahead, read where
 * the MAC keeps it (src/mac/core/ft_resp.c), and is sent if the MAC then hands out the same. Only reads the MAC's state.
 * Its header is built ahead too, with the feedback the MAC will most likely give: building it when the child's header
 * is read keeps the reader from the packet's symbols for 0.15 ms. */
#include <string.h>

#include <onrp/node.h>

#include "radio.h"

#define PUBLISHED 0x80000000U /* ft_resp.c: valid; bit 16 which buffer; the child's Short RD ID */
#define AFTER     (7U * ONRP_PHY_SUBSLOT_TICKS)

static const struct onrp_node *of;

void radio_answers_of(const struct onrp_node *node) { of = node; }

bool radio_answer_expected(uint64_t start, uint64_t end, struct onrp_phy_tx *tx, uint32_t *key)
{
	if (of == NULL || of->ft == NULL || of->ft->ft == NULL || phy_responder().fn == NULL) return false;
	for (unsigned int i = 0; i < ONRP_MAC_CHILD_MAX; i++) {
		const struct onrp_mac_child_data *d = &of->ft->ft->child[i].d;
		const uint32_t w = __atomic_load_n(&d->pub, __ATOMIC_ACQUIRE);
		const struct onrp_mac_resp *r = &d->resp[(w >> 16) & 1U];

		if ((w & PUBLISHED) == 0U || d->resp_at <= start || d->resp_at > end + AFTER) continue;
		*key = r->handle;
		/* The feedback as radio_answer_ask() makes it: a child's packets have process 0 (data_priv.h), and the
		 * link's quality changes seldom. */
		*tx = (struct onrp_phy_tx){.receiver_id = (uint16_t)w, .mcs = r->mcs, .tx_power = r->tx_power, .hdr = (enum onrp_phy_hdr)r->hdr,
					   .harq = r->harq, .carrier = r->carrier, .data = r->buf, .len = r->len,
					   .fb = {.format = ONRP_PHY_FB_FORMAT_1,
						  .info = onrp_phy_fb1_info(0, true, 0, (uint8_t)(__atomic_load_n(&d->cqi_pub, __ATOMIC_ACQUIRE) & 0xfU))}};
		return true;
	}
	return false;
}

struct radio_packet *radio_answer_ask(const struct onrp_phy_harq_req *in, uint32_t *handle, uint64_t *start)
{
	const struct phy_responder to = phy_responder();
	const struct onrp_phy_plcf *h = &in->plcf;
	struct onrp_phy_harq_req req = *in;
	struct onrp_phy_plcf mine;
	uint8_t header[ONRP_PHY_PLCF_MAX_LEN];

	/* 5.5.2: only these get one. */
	if (to.fn == NULL || h->type != ONRP_PHY_PLCF_TYPE_2 || h->format != ONRP_PHY_FMT_HARQ || h->short_network_id != (phy_network() & 0xffU) ||
	    h->receiver_id != phy_short_id()) return NULL;
	struct onrp_phy_tx resp = {.receiver_id = h->transmitter_id, .fb = {.format = ONRP_PHY_FB_FORMAT_1, .info = onrp_phy_fb1_info(h->harq.process, false, 0, 0)}};

	req.resp_time = onrp_phy_harq_resp_time(req.stf_time, h->subslots, to.grid_set ? to.grid : req.stf_time, ONRP_PHY_HARQ_DELAY_MAX);
	if (!to.fn(phy_self(), &req, &resp, to.user)) return NULL;
	radio_count.asked++;
	resp.receiver_id = h->transmitter_id;
	resp.lbt_period = 0;
	resp.fb.format = ONRP_PHY_FB_FORMAT_1;
	/* ACK: with wrong data nothing is sent at all, and the child repeats (radio_tx.c). */
	resp.fb.info = onrp_phy_fb1_info(h->harq.process, true, ONRP_PHY_FB1_BS(resp.fb.info), ONRP_PHY_FB1_CQI(resp.fb.info));
	*handle = resp.handle;
	*start = resp.start_time != 0U ? resp.start_time : req.resp_time;

	struct radio_packet *p = radio_packet_like(&resp);

	if (p == NULL || onrp_phy_tx_plcf(&resp, phy_network(), phy_short_id(), &mine) != 0 || mine.subslots != p->b.subslots ||
	    onrp_phy_plcf_pack(&mine, header) != p->b.header_len) {
		if (p != NULL) radio_packet_give(p);
		radio_count.not_built++;
		phy_done(resp.handle, ONRP_PHY_ERR_NOT_SENT);
		return NULL;
	}
	if (memcmp(header, p->header, p->b.header_len) == 0) return p; /* the one foreseen */
	radio_count.other_header++;
	memcpy(p->header, header, p->b.header_len);
	nr_build_header(&p->b, p->x);
	(void)nr_up_middle(p->x, p->samples, NR_BUILD_HEADER, NR_BUILD_DATA, p->middle);
	return p;
}
