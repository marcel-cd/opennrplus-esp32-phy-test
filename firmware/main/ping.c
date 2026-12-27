/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* ping: a test packet, and the answer of a Nordic board in `pp pong`. The answer says how the board heard the packet. */
#include <errno.h>

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "link.h"
#include "listen.h"
#include "sdr_os.h"
#include "send.h"

#define EARLY_US 400U /* the receiver is on so long before the answer */

static struct nr_ci *x;

/* The oscillator's settings for both frequencies, found once and kept by the driver. In the receiver: this sends
 * nothing. */
int send_fast(uint32_t channel, uint32_t settle_us)
{
	esp_sdr_fastlock_reset();
	if (settle_us == 0U) return 0;
	esp_sdr_fastlock_set_settle(3000U);
	esp_sdr_fastlock_enable(1);
	int ret = listen_tune(channel); /* and the kHz, the same for both */

	if (ret == 0) ret = esp_sdr_set_freq(esp_sdr_get_freq() - 4U);
	esp_sdr_fastlock_set_settle(settle_us);
	return ret;
}

/* The answer to packet number, with its header and data; or how far it came. */
static bool answer(size_t n, uint32_t number, uint64_t first, uint64_t start)
{
	struct nr_packet p = {0};
	uint8_t out[256];
	unsigned int found = 0, headers = 0;

	for (size_t from = 0; nr_find(x, n, from, &p) == 0; from = p.start + 200U) {
		found++;
		if (nr_header(x, n, &p) != 0) continue;
		headers++;
		const bool ours = p.header_len == 10U && p.header[5] == SEND_ID >> 8 && p.header[6] == (SEND_ID & 0xffU);
		const int len = nr_data(x, n, &p, SEND_NET, out);

		if (!ours || len < 10 || out[0] != 0xD1 || out[1] != 2U || out[2] != (uint8_t)number) continue;
		const int32_t us = (int32_t)((int64_t)(first - start) / 240) + (int32_t)(p.start * 1000U / 1728U);
		const int rssi = (int16_t)(out[6] | out[7] << 8), snr = (int16_t)(out[8] | out[9] << 8);

		link_printf("  answer after %ld us: MCS%u %u subslots, sync %u%%, level %d; there: RSSI %d.%d dBm, SNR %d.%02d dB\n",
			    (long)us, p.mcs, p.subslots, (unsigned int)(p.sync * 100.0f), (int)p.level, rssi / 2, (rssi & 1) * 5,
			    snr / 4, (snr & 3) * 25);
		return true;
	}
	link_printf("  no answer: %u packets found, %u headers\n", found, headers);
	return false;
}

int ping_run(uint32_t channel, uint32_t count, uint32_t mcs, uint32_t power_step, uint32_t settle_us, uint32_t answer_us)
{
	uint32_t answers = 0, sent = 0;
	int ret;

	if (!send_allowed(channel, count, mcs, power_step) || (settle_us != 0U && settle_us < 20U) || settle_us > 3000U ||
	    answer_us < EARLY_US || answer_us > 20000U) {
		return -EINVAL;
	}
	x = listen_memory();
	if (x == NULL) return -ENOMEM;
	ret = send_fast(channel, settle_us);
	if (ret == 0) ret = esp_sdr_tx_set_gain((int)power_step);
	for (uint32_t i = 0; ret == 0 && i < count && !link_pending(); i++) {
		struct send_result r = {0};
		struct esp_sdr_rx_span span;
		size_t n = 0;

		ret = send_ping(channel, i, mcs, &r);
		if (ret != 0) break;
		sent++;
		const int heard = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RX_SPAN_MAX,
							     r.start + sdr_us_to_cycles(answer_us - EARLY_US), 20000U, NULL, NULL, &span);

		link_printf("ping %lu: MCS%lu, power step %lu; %lu us to send, %lu us back\n", (unsigned long)i, (unsigned long)mcs,
			    (unsigned long)power_step, (unsigned long)r.to_send_us, (unsigned long)r.to_receive_us);
		if (heard != 0) {
			link_printf("  not received: %d\n", heard);
			continue;
		}
		nr_front_reset();
		for (unsigned int s = 0; s < span.segs; s++) n = nr_front(span.seg[s].words, span.seg[s].count, x, NR_STREAM_MEMORY);
		answers += answer(n, i, span.t0, r.start);
	}
	link_printf("%lu sent, %lu answers\n", (unsigned long)sent, (unsigned long)answers);
	listen_untune();
	esp_sdr_fastlock_reset();
	(void)esp_sdr_tx_set_gain(0);
	return ret;
}
