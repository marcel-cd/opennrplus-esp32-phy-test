/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Sending: radio.h. The packet is built already (radio_build.c); here its words go into the banks, and out. */
#include <math.h>

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "esp_sdr_priv.h"
#include "radio.h"
#include "stream.h"

#define LEAD     ((int64_t)(NR_UP_LEAD * 6.0f + 0.5f)) /* cycles before the packet's first sample */
#define ON_EARLY (450LL * RADIO_CYCLES_US)  /* the transmitter is switched on so long before: 0.25 ms to settle */
#define FILL     (750LL * RADIO_CYCLES_US)  /* three banks by this core */
#define DELAY    720LL /* 3 us: the receiver's and the transmitter's constant delays together (uplink) */
#define ARM      1000LL /* the driver's wait for the exact cycle */
#define LISTEN   (350LL * RADIO_CYCLES_US)  /* listening before a send: 128 us, and the receiver's start and end */

static size_t listened; /* samples of the listening, in radio_memory() */

static void listen_begin(uint32_t cycle)
{
	(void)cycle;
	nr_front_reset();
	listened = 0;
}

static void listen_words(const uint32_t *w, uint32_t count) { listened = nr_front(w, count, radio_memory(), NR_STREAM_MEMORY); }

static bool listen_more(void) { return false; } /* one unit: 128 us, three symbols */

/* TS 103 636-4 5.1.3 wants the channel measured right before the packet: here it ends 1.2 ms before it, the time the
 * banks and the transmitter take; 0.7 ms when the send before left less. With the receiver's own loop (stream.h): the
 * driver's capture takes 0.8 ms for these 0.13. */
static bool quiet(int8_t limit_dbm)
{
	static const struct stream_user user = {listen_begin, listen_words, listen_more, NULL};
	const struct nr_ci *x = radio_memory();
	struct stream_stats stats;
	uint64_t sum = 0;

	if (stream_run(&user, &stats) != 0) return false;
	for (size_t i = 32; i < listened; i++) sum += (uint32_t)((int32_t)x[i].re * x[i].re) + (uint32_t)((int32_t)x[i].im * x[i].im);
	return listened > 64U && radio_dbm(sqrtf((float)(sum / (listened - 32U)))) <= limit_dbm;
}

static int transmitter_on(uint16_t channel)
{
	radio_on_receive = false;
	const int ret = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, radio_channel_mhz(channel));

	if (ret == 0) esp_sdr_tx_cpu_own(); /* the banks can be written now */
	return ret;
}

/* The transmitter is on. Off again after it, on the receiver's frequency: that of the operation that waits, so that
 * it need not tune (0.2 ms); an even channel's settings are not kept (radio.c). */
static enum onrp_phy_result play(const struct radio_packet *p, uint16_t channel, int64_t start, bool send)
{
	const bool in_time = start - LEAD - (int64_t)sdr_cycles64() > ARM;
	const int ret = send && in_time ? esp_sdr_tx_fire_frame(p->plan.counts, (uint32_t)(start - LEAD)) : 0;
	const uint16_t next = phy_next_channel();

	if (next >= RADIO_CHANNEL_MIN && next <= RADIO_CHANNEL_MAX && next % 2U != 0U) channel = next;
	const int off = esp_sdr_tx_loop_end_on(radio_channel_mhz(channel) + 4U);

	if (off == 0) radio_channel_is(channel);
	if (!send) return ONRP_PHY_ERR_NOT_SENT;
	if (!in_time) return ONRP_PHY_ERR_LATE;
	return ret == 0 ? ONRP_PHY_OK : ONRP_PHY_ERR_RADIO;
}

enum onrp_phy_result radio_tx_answer(struct radio_answer *a, uint16_t channel)
{
	const int64_t start = a->start - DELAY;

	if (transmitter_on(channel) != 0) {
		a->banks = -1;
		radio_count.failed++;
		return ONRP_PHY_ERR_RADIO;
	}
	a->banks = 1;
	radio_fill(a->packet, 0);
	while (a->decoded == 0 && start - LEAD - (int64_t)sdr_cycles64() > ARM + 10LL * RADIO_CYCLES_US) {
	}
	const int decoded = a->decoded;
	const int32_t left = (int32_t)((start - LEAD - (int64_t)sdr_cycles64()) / RADIO_CYCLES_US);
	const enum onrp_phy_result ret = play(a->packet, channel, start, decoded > 0);

	if (decoded > 0) radio_count.spare_us = MIN(radio_count.spare_us, left);
	if (ret == ONRP_PHY_OK) radio_count.answered++;
	else if (decoded < 0) radio_count.wrong++;
	else radio_count.too_late++;
	return ret;
}

enum onrp_phy_result radio_tx(const struct radio_op *op)
{
	const int64_t start = radio_cycles(op->start) - DELAY;
	struct radio_packet *p;
	enum onrp_phy_result ret = ONRP_PHY_ERR_LATE;

	radio_count.tx++;
	if (op->channel < RADIO_CHANNEL_MIN || op->channel > RADIO_CHANNEL_MAX) return ONRP_PHY_ERR_INVALID;
	while ((p = radio_packet_take(op->handle)) == NULL && (int64_t)sdr_cycles64() < start - ON_EARLY) {
	}
	if (p == NULL) {
		radio_count.late++;
		return ONRP_PHY_ERR_LATE;
	}
	if (op->tx.lbt) {
		radio_rx_idle();
		const int tuned = radio_channel(op->channel);

		while ((int64_t)sdr_cycles64() < start - ON_EARLY - FILL - LISTEN) { /* as late as the rest allows */
		}
		if (tuned != 0 || !quiet(op->tx.lbt_dbm)) {
			radio_count.busy++;
			radio_packet_give(p);
			return ONRP_PHY_ERR_LBT_BUSY;
		}
	}
	/* The banks first, when there is time: the transmitter is on for shorter then. */
	const bool first = start - (int64_t)sdr_cycles64() > ON_EARLY + FILL;

	for (unsigned int b = 0; b < 3U && first; b++) radio_fill(p, b);
	while ((int64_t)sdr_cycles64() < start - ON_EARLY - (first ? 0 : FILL)) {
	}
	if (phy_canceled()) {
		ret = ONRP_PHY_ERR_CANCELED;
	} else if (transmitter_on(op->channel) != 0) {
		ret = ONRP_PHY_ERR_RADIO;
		radio_count.failed++;
	} else {
		for (unsigned int b = 0; b < 3U && !first; b++) radio_fill(p, b);
		ret = play(p, op->channel, start, true);
		if (ret == ONRP_PHY_ERR_LATE) radio_count.late++;
	}
	radio_packet_give(p);
	return ret;
}
