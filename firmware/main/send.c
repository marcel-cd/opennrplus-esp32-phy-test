/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* send: test packets on the air, pings that a Nordic board in `pp pong` logs and answers (OpenNR+
 * firmware/stack/src/bench). The banks are filled before the transmitter is on, as its carrier
 * can be heard from then on. */
#include <string.h>

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "esp_sdr_priv.h"
#include "listen.h"
#include "link.h"
#include "nr_build.h"
#include "nr_up.h"
#include "sdr_os.h"
#include "send.h"

#define COUNT_MAX  60U
#define POWER_MAX  10U /* of 17: by the ladder's table (esp_sdr_tx.c) 37 dB above step 0, 12 below the strongest */
#define PAUSE_MS   1000U
#define CAPTURES   12U /* of 2.88 ms before each packet: more than three frames */
#define FIRST      1000U /* before the first one: about 5 s, as beacons are 2 s apart */
#define BLOCK      64U
#define BUSY       6U  /* times the median power of a block */
#define LEAD       ((uint64_t)(NR_UP_LEAD * 6.0f + 0.5f)) /* cycles before a packet's first sample */
#define ON_EARLY   144000LL /* the transmitter is switched on 600 us before a planned packet: settle at most 300 us */
#define LONG       4U  /* blocks of 37 us in a row */

_Static_assert(NR_STREAM_MEMORY >= NR_BUILD_MAX + 64U, "the packet and its data");
_Static_assert(NR_UP_HOLE * 6U == ESP_SDR_SEAM_CYCLES, "the hole between two banks");

extern int32_t esp_sdr_fofs_khz;

/* 1884.4 to 1886.1 MHz: the OpenNR+ network beside it was on 1657, 1665 and 1669 to 1677. */
static bool allowed(uint32_t channel)
{
	return channel >= 1660U && channel <= 1662U;
}

/* Whether the channel is in use: LONG blocks in a row above BUSY times the median. The radio makes spikes of
 * 0.7 us at its own frequency, one block here, two at most; the shortest packet lasts five. */
static bool burst(const struct nr_ci *x, size_t n, uint32_t *power)
{
	uint32_t level[NR_STREAM_MEMORY / BLOCK], sorted[NR_STREAM_MEMORY / BLOCK];
	size_t blocks = 0, row = 0;

	for (size_t i = BLOCK; i + BLOCK <= n; i += BLOCK) { /* without the filter's start */
		uint64_t sum = 0;

		for (size_t j = i; j < i + BLOCK; j++) sum += (uint32_t)((int32_t)x[j].re * x[j].re) + (uint32_t)((int32_t)x[j].im * x[j].im);
		const uint32_t v = (uint32_t)(sum / BLOCK);
		size_t k = blocks;

		level[blocks++] = v;
		for (; k > 0U && sorted[k - 1U] > v; k--) sorted[k] = sorted[k - 1U];
		sorted[k] = v;
	}
	*power = blocks != 0U ? sorted[blocks / 2U] : 0U;
	for (size_t i = 0; i < blocks; i++) {
		row = level[i] > BUSY * NR_MAX(*power, 1U) ? row + 1U : 0U;
		if (row == LONG) return true;
	}
	return false;
}

/* Whether a packet is on this channel: with a header that can be read. The search alone also finds what a strong
 * packet a few channels away leaves here. */
static bool packet(const struct nr_ci *x, size_t n)
{
	struct nr_packet p = {0};

	for (size_t from = 0; nr_find(x, n, from, &p) == 0; from = p.start + 200U) {
		if (nr_header(x, n, &p) == 0) return true;
	}
	return false;
}

/* Whether a packet or, if bursts count, a burst was heard; the median power of a block to *power. A burst can
 * be a strong packet 3 or 4 channels above, which nr_front lowers by about 30 dB only. */
static int listen(uint32_t channel, unsigned int captures, bool bursts, struct nr_ci *x, bool *busy, uint32_t *power)
{
	int ret = listen_tune(channel);
	unsigned int good = 0;

	*busy = false;
	for (unsigned int c = 0; ret == 0 && c < 3U * captures && good < captures && !*busy; c++) {
		struct esp_sdr_rx_span span;
		size_t n = 0;

		if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RX_SPAN_MAX, 0, 0, NULL, NULL, &span) != 0) continue;
		if (++good % 64U == 0U) sdr_sleep_ms(1); /* the idle task of this core */
		nr_front_reset();
		for (unsigned int s = 0; s < span.segs; s++) n = nr_front(span.seg[s].words, span.seg[s].count, x, NR_STREAM_MEMORY);
		const bool heard = packet(x, n), loud = burst(x, n, power) && bursts;

		*busy = heard || loud;
		if (!*busy) continue;
		link_printf("%lu: %s\n", (unsigned long)channel, heard ? "a packet" : "a burst");
		link_send(&span, esp_sdr_get_freq()); /* the recording, to see what it was */
	}
	return ret != 0 ? ret : good < captures && !*busy ? -EIO : 0;
}

static int64_t wait_until(int64_t cycle)
{
	int64_t now;

	do {
		now = (int64_t)sdr_cycles64();
	} while (now < cycle);
	return now;
}

int send_at(uint32_t channel, int64_t start, struct send_result *r)
{
	const uint32_t khz = 450144U + channel * 864U; /* TS 103 636-2 5.4.2: the carrier in the channel's middle */
	const uint32_t words = (uint32_t)(r->counts[0] + r->counts[1] + r->counts[2]) + 2U * NR_UP_HOLE;

	esp_sdr_fofs_khz = (int32_t)(khz % 1000U);
	if (start != 0) (void)wait_until(start - ON_EARLY);
	const uint64_t t = sdr_cycles64();
	int ret = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, khz / 1000U);

	if (ret != 0) return ret;
	esp_sdr_tx_cpu_own();
	const uint64_t ready = sdr_cycles64(), at = start != 0 ? (uint64_t)start - LEAD : ready + sdr_us_to_cycles(50);

	ret = (int64_t)(at - ready) < 1000 ? -ETIME : esp_sdr_tx_fire_frame(r->counts, (uint32_t)at);
	/* To the receiver's frequency, nr_front's 4 MHz above: listen_tune()'s, with the same kHz. */
	const int back = esp_sdr_tx_loop_end_on(khz / 1000U + 4U);
	const uint64_t end = sdr_cycles64();

	r->start = at + LEAD;
	r->to_send_us = sdr_cycles_to_us((uint32_t)(ready - t));
	r->to_receive_us = sdr_cycles_to_us((uint32_t)(end - at) - words * 6U);
	return ret != 0 ? ret : back;
}

bool send_allowed(uint32_t channel, uint32_t count, uint32_t mcs, uint32_t power_step)
{
	return power_step <= POWER_MAX && allowed(channel) && count != 0U && count <= COUNT_MAX && (mcs == 1U || mcs == 3U);
}

int send_prepare(uint32_t channel, bool first, uint32_t mcs, const uint8_t *message, size_t len, struct send_result *r)
{
	uint32_t *const banks[3] = {__esp_sdr_bank_start, __esp_sdr_bank1_start, __esp_sdr_bank0_start};
	const uint8_t subslots = mcs == 1U ? 3U : 4U;
	struct nr_ci *x = listen_memory();
	uint8_t *data = (uint8_t *)(x + NR_BUILD_MAX); /* behind the packet; written after listening */
	/* Type 2 header, format 001 (TS 103 636-4 6.2.1): to everyone, no feedback. */
	const uint8_t header[10] = {(uint8_t)(0x20U | (subslots - 1U)), SEND_NET & 0xffU, SEND_ID >> 8, SEND_ID & 0xffU,
				    (uint8_t)mcs, 0xff, 0xff};
	const struct nr_build b = {.header = header, .header_len = sizeof(header), .mcs = (uint8_t)mcs,
				   .subslots = subslots, .data = data, .network_id = SEND_NET, .len = nr_octets(mcs, subslots)};
	bool busy = false;

	if (x == NULL) return -ENOMEM;
	int ret = first ? listen(channel, FIRST, false, x, &busy, &r->noise) : 0; /* for packets on this channel */

	if (ret == 0 && !busy) ret = listen(channel, CAPTURES, true, x, &busy, &r->noise);
	if (ret != 0 || busy) return ret != 0 ? ret : -EBUSY;
	for (size_t j = 0; j < b.len; j++) data[j] = j < len ? message[j] : (uint8_t)j;
	if (nr_up_banks(x, nr_build(&b, x), banks, r->counts) != 0) return -EINVAL;
	r->octets = (uint32_t)b.len;
	return 0;
}

int send_ping(uint32_t channel, uint32_t number, uint32_t mcs, struct send_result *r)
{
	/* A ping: magic, type, number, its size (the answer's too), two values that only answers have. */
	const uint8_t ping[10] = {0xD1, 1, (uint8_t)number, 0, sizeof(ping)};

	if (number != 0U) sdr_sleep_ms(PAUSE_MS);
	const int ret = send_prepare(channel, number == 0U, mcs, ping, sizeof(ping), r);

	return ret != 0 ? ret : send_at(channel, 0, r);
}

int send_run(uint32_t channel, uint32_t count, uint32_t mcs, uint32_t power_step)
{
	int ret;

	if (!send_allowed(channel, count, mcs, power_step)) return -EINVAL;
	ret = esp_sdr_tx_set_gain((int)power_step);
	for (uint32_t i = 0; ret == 0 && i < count && !link_pending(); i++) {
		struct send_result r = {0};

		ret = send_ping(channel, i, mcs, &r);
		if (ret == -EBUSY) break;
		link_printf("packet %lu on %lu: MCS%lu, %lu octets, power step %lu; noise before %lu; %lu us to send, %lu us back; %s\n",
			    (unsigned long)i, (unsigned long)channel, (unsigned long)mcs, (unsigned long)r.octets, (unsigned long)power_step,
			    (unsigned long)r.noise, (unsigned long)r.to_send_us, (unsigned long)r.to_receive_us, ret == 0 ? "sent" : "FAILED");
	}
	listen_untune();
	(void)esp_sdr_tx_set_gain(0);
	return ret;
}

int send_quiet(uint32_t channel)
{
	struct nr_ci *x = listen_memory();
	uint32_t power = 0;
	bool busy = false;

	if (x == NULL) return -ENOMEM;
	const int ret = listen(channel, FIRST, true, x, &busy, &power);

	listen_untune();
	if (ret == 0) link_printf("%lu: %s, noise %lu\n", (unsigned long)channel, busy ? "in use" : "quiet", (unsigned long)power);
	return ret != 0 ? ret : busy ? -EBUSY : 0;
}
