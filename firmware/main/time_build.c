/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* build: how long the chip takes to build a packet and to convert it for the radio. Nothing is sent: the
 * samples go to our decoder, the radio's words stay in memory. */
#include <string.h>

#include "check.h"
#include "esp_sdr_priv.h"
#include "link.h"
#include "listen.h"
#include "nr_build.h"
#include "nr_up.h"
#include "sdr_os.h"

#define ROUNDS 50U
#define BEFORE 64U /* samples of silence around the packet */
#define BANKS  3U
#define BANK   16380U /* words of a bank, in whole units of the converter */
#define NET    0x00DECE01U

static int one(struct nr_ci *x, const char *name, uint8_t header_len, uint8_t mcs, uint8_t subslots)
{
	static uint8_t header[10], data[256], back[256];
	uint32_t sum = 0, first = 0, worst = 0, right = 0;
	size_t n = 0;

	for (unsigned int i = 0; i < NR_B_COUNT; i++) nr_build_times[i] = 0;
	for (unsigned int r = 0; r <= ROUNDS; r++) {
		const struct nr_build b = {.header = header, .header_len = header_len, .mcs = mcs, .subslots = subslots,
					   .data = data, .len = nr_octets(mcs, subslots), .network_id = NET};
		struct nr_packet p = {0};

		if (b.len == 0U || b.len > sizeof(data)) return -EINVAL;
		sdr_random_fill(header, sizeof(header));
		sdr_random_fill(data, sizeof(data));
		header[0] = (uint8_t)(subslots - 1U);
		header[4] = mcs;
		memset(x, 0, (BEFORE * 2U + NR_BUILD_MAX + 64U) * sizeof(*x));
		if (r == 1U) {
			for (unsigned int i = 0; i < NR_B_COUNT; i++) nr_build_times[i] = 0;
		}
		const uint32_t t = sdr_cycles32();

		n = nr_build(&b, x + BEFORE);
		const uint32_t us = sdr_cycles_to_us(sdr_cycles32() - t);

		if (r == 0U) {
			first = us; /* fills caches and tables */
			continue;
		}
		sum += us;
		worst = MAX(worst, us);
		right += nr_find(x, n + 2U * BEFORE, 0, &p) == 0 && nr_header(x, n + 2U * BEFORE, &p) == 0 &&
			 p.header_len == header_len && memcmp(p.header, header, header_len) == 0 &&
			 nr_data(x, n + 2U * BEFORE, &p, NET, back) == (int)b.len && memcmp(back, data, b.len) == 0;
	}
	link_printf("%s: MCS%u %u subslots, %u octets: %lu us (first %lu, at most %lu); coding %lu, matching %lu, symbols %lu; "
		    "%lu of %u read back\n", name, mcs, subslots, (unsigned int)nr_octets(mcs, subslots),
		    (unsigned long)(sum / ROUNDS), (unsigned long)first, (unsigned long)worst,
		    (unsigned long)sdr_cycles_to_us(nr_build_times[NR_B_CODE] / ROUNDS),
		    (unsigned long)sdr_cycles_to_us(nr_build_times[NR_B_MATCH] / ROUNDS),
		    (unsigned long)sdr_cycles_to_us(nr_build_times[NR_B_SYMBOLS] / ROUNDS), (unsigned long)right, ROUNDS);
	return right == ROUNDS ? 0 : -EIO;
}

/* A fixed packet to 40 MS/s, into the radio's three banks; the checksum is the one pc/uptest.py prints. */
static int convert(struct nr_ci *x)
{
	uint32_t *const banks[BANKS] = {__esp_sdr_bank_start, __esp_sdr_bank1_start, __esp_sdr_bank0_start};
	static uint8_t header[10], data[209];
	const struct nr_build b = {.header = header, .header_len = 10U, .mcs = 3U, .subslots = 4U, .data = data,
				   .len = sizeof(data), .network_id = NET};
	uint32_t sum = 0, first = 0, worst = 0, check = 0;

	for (unsigned int i = 0; i < sizeof(header); i++) header[i] = (uint8_t)(17U * i + 1U);
	for (unsigned int i = 0; i < sizeof(data); i++) data[i] = (uint8_t)(37U * i);
	header[0] = header[4] = 3U;
	const size_t n = nr_build(&b, x), words = nr_up_words(n);

	if (n == 0U || words > BANKS * BANK) return -EINVAL;
	for (unsigned int r = 0; r <= ROUNDS; r++) {
		const uint32_t t = sdr_cycles32();

		nr_up_start(x, n);
		for (size_t at = 0; at < words; at += BANK) nr_up_next(banks[at / BANK], MIN(words - at, BANK));
		const uint32_t us = sdr_cycles_to_us(sdr_cycles32() - t);

		if (r == 0U) {
			first = us;
			continue;
		}
		sum += us;
		worst = MAX(worst, us);
	}
	for (size_t i = 0; i < words; i++) check = (check ^ banks[i / BANK][i % BANK]) * 16777619U;
	link_printf("to 40 MS/s: %u words, %lu us to play; made in %lu us (first %lu, at most %lu); checksum %08lx\n",
		    (unsigned int)words, (unsigned long)(words / 40U), (unsigned long)(sum / ROUNDS), (unsigned long)first,
		    (unsigned long)worst, (unsigned long)check);
	return 0;
}

int time_build(void)
{
	struct nr_ci *x = listen_memory();
	int ret;

	if (x == NULL) return -ENOMEM;
	nr_clock = sdr_cycles32;
	ret = one(x, "data", 10U, 3U, 4U);
	if (ret == 0) ret = one(x, "joining", 10U, 1U, 3U);
	if (ret == 0) ret = one(x, "beacon", 5U, 1U, 3U);
	nr_clock = NULL;
	if (ret == 0) ret = convert(x);
	return ret;
}
