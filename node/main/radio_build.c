/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Packets built ahead: radio.h. In the reader's task, for they share the decoder's working memory; two steps of
 * about 0.6 ms each, so that a header arriving meanwhile is not read much later. */
#include <string.h>

#include "esp_sdr_priv.h"
#include "radio.h"

#define PACKETS 4U
#define WANTS   (2U * RADIO_OPS + 2U)
#define KEPT    (NR_BUILD_DATA + 80U) /* samples that change with the header, and the filter's length */

static struct radio_packet packets[PACKETS];
static struct nr_ci *whole; /* of the packet between the two steps */
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t *const banks[3] = {__esp_sdr_bank_start, __esp_sdr_bank1_start, __esp_sdr_bank0_start};

struct want {
	uint32_t key;
	bool answer;
	uint64_t start;
	struct onrp_phy_tx tx;
};

int radio_build_init(void)
{
	whole = radio_fast(NR_BUILD_MAX * sizeof(*whole));
	if (whole == NULL) return -ENOMEM;
	for (unsigned int i = 0; i < PACKETS; i++) {
		packets[i].middle = radio_fast(nr_up_middle(NULL, NR_BUILD_MAX, 0, 0, NULL) * sizeof(struct nr_ci));
		packets[i].x = radio_fast(KEPT * sizeof(struct nr_ci));
		if (packets[i].middle == NULL || packets[i].x == NULL) return -ENOMEM;
	}
	return 0;
}

static unsigned int wanted(struct want *w)
{
	struct radio_head h[RADIO_OPS + 1U];
	const unsigned int ops = phy_heads(h, RADIO_OPS + 1U);
	unsigned int n = 0;

	for (unsigned int i = 0; i < ops; i++) {
		w[n].start = h[i].start;
		w[n].answer = h[i].type == RADIO_RX;
		w[n].key = h[i].handle;
		if (h[i].type == RADIO_TX || (h[i].type == RADIO_RX && radio_answer_expected(h[i].start, h[i].end, &w[n].tx, &w[n].key))) n++;
	}
	return n;
}

static bool is(const struct radio_packet *p, const struct want *w) { return p->state != PACKET_FREE && p->answer == w->answer && p->key == w->key; }

/* The most urgent one that is not there, with a place for it. */
static struct radio_packet *place(const struct want *w, unsigned int n, const struct want **which)
{
	struct radio_packet *to = NULL;

	portENTER_CRITICAL(&mux);
	for (unsigned int i = 0; i < PACKETS; i++) {
		bool on = packets[i].playing;

		for (unsigned int k = 0; k < n && !on; k++) on = is(&packets[i], &w[k]);
		if (!on) packets[i].state = PACKET_FREE;
	}
	*which = NULL;
	for (unsigned int k = 0; k < n; k++) {
		bool there = false;

		for (unsigned int i = 0; i < PACKETS && !there; i++) there = is(&packets[i], &w[k]);
		if (!there && (*which == NULL || w[k].start < (*which)->start)) *which = &w[k];
	}
	for (unsigned int i = 0; i < PACKETS && *which != NULL; i++) {
		struct radio_packet *p = &packets[i];

		if (p->playing) continue;
		if (p->state == PACKET_FREE) {
			to = p;
			break;
		}
		if (p->start > (*which)->start && (to == NULL || p->start > to->start)) to = p;
	}
	if (to != NULL) to->state = PACKET_FREE;
	portEXIT_CRITICAL(&mux);
	return to;
}

static bool begin(struct radio_packet *p, const struct want *w)
{
	static EXT_RAM_BSS_ATTR struct radio_op op;
	struct onrp_phy_plcf h;

	p->key = w->key;
	p->answer = w->answer;
	p->start = w->start;
	p->b = (struct nr_build){.header = p->header, .data = p->data};
	if (w->answer) {
		p->tx = w->tx;
		p->tx.data = p->data;
		if (w->tx.len > RADIO_DATA_MAX || onrp_phy_tx_plcf(&w->tx, phy_network(), phy_short_id(), &h) != 0) return false;
		const int n = onrp_phy_plcf_pack(&h, p->header);

		if (n < 0) return false;
		memcpy(p->data, w->tx.data, w->tx.len);
		p->b.header_len = (uint8_t)n;
		p->b.mcs = h.mcs;
		p->b.subslots = h.subslots;
		p->b.len = w->tx.len;
		p->b.network_id = phy_network();
	} else {
		if (!phy_op(w->key, &op)) return false;
		memcpy(p->header, op.tx.header, sizeof(p->header));
		memcpy(p->data, op.tx.data, op.tx.len);
		p->b.header_len = op.tx.header_len;
		p->b.mcs = op.tx.mcs;
		p->b.subslots = op.tx.subslots;
		p->b.len = op.tx.len;
		p->b.network_id = op.network_id;
	}
	p->samples = nr_build(&p->b, whole);
	return p->samples != 0U;
}

static bool finish(struct radio_packet *p)
{
	memcpy(p->x, whole, NR_MIN(KEPT, p->samples) * sizeof(*whole));
	(void)nr_up_middle(whole, p->samples, 0, p->samples, p->middle);
	return nr_up_plan(whole, p->samples, &p->plan) == 0;
}

bool radio_build_step(void)
{
	static EXT_RAM_BSS_ATTR struct want w[WANTS];
	const int64_t t = esp_timer_get_time();
	const unsigned int n = wanted(w);
	const struct want *which = NULL;
	struct radio_packet *p = NULL;
	bool ok;

	for (unsigned int i = 0; i < PACKETS; i++) {
		if (packets[i].state == PACKET_SAMPLES) p = &packets[i];
	}
	if (p != NULL) {
		ok = finish(p);
		if (ok) radio_count.built++;
		__atomic_store_n(&p->state, ok ? PACKET_READY : PACKET_FREE, __ATOMIC_RELEASE);
	} else {
		p = place(w, n, &which);
		if (p == NULL) return false;
		ok = begin(p, which);
		__atomic_store_n(&p->state, ok ? PACKET_SAMPLES : PACKET_FREE, __ATOMIC_RELEASE);
	}
	radio_count.build_us = MAX(radio_count.build_us, (uint32_t)(esp_timer_get_time() - t));
	return ok;
}

struct radio_packet *radio_packet_take(uint32_t handle)
{
	struct radio_packet *p = NULL;

	portENTER_CRITICAL(&mux);
	for (unsigned int i = 0; i < PACKETS && p == NULL; i++) {
		if (packets[i].state == PACKET_READY && !packets[i].answer && packets[i].key == handle) p = &packets[i];
	}
	if (p != NULL) p->playing = true;
	portEXIT_CRITICAL(&mux);
	return p;
}

void radio_packet_give(struct radio_packet *p)
{
	portENTER_CRITICAL(&mux);
	p->state = PACKET_FREE; /* an answer has another header now, too */
	p->playing = false;
	portEXIT_CRITICAL(&mux);
	xTaskNotifyGive(radio_reader);
}

struct radio_packet *radio_packet_like(const struct onrp_phy_tx *tx)
{
	for (unsigned int i = 0; i < PACKETS; i++) {
		struct radio_packet *p = &packets[i];

		if (p->state != PACKET_READY || !p->answer || p->playing || p->tx.len != tx->len || p->tx.mcs != tx->mcs || p->tx.hdr != tx->hdr) continue;
		if (memcmp(p->data, tx->data, tx->len) != 0) continue;
		p->playing = true;
		return p;
	}
	return NULL;
}

void radio_fill(const struct radio_packet *p, unsigned int bank) { nr_up_from(p->middle, p->plan.begin[bank], banks[bank], p->plan.made[bank]); }
