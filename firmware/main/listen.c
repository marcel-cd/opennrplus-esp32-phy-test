/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <esp_sdr/esp_sdr.h>

#include "bench_data.h"
#include "link.h"
#include "listen.h"
#include "nr.h"
#include "sdr_os.h"

_Static_assert(NR_STREAM_MEMORY >= 5000U, "one memory for both");
#define SAMPLES 5000U /* 2.88 ms at 1.728 MS/s, and a few */

/* esp_sdr's offset beside the whole MHz; it has no call for it. */
extern int32_t esp_sdr_fofs_khz;

static struct nr_ci *x;
static bool ready;

static void *internal(size_t n) { return heap_caps_aligned_alloc(16, n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT); }

static uint32_t us_since(uint32_t t) { return sdr_cycles_to_us(sdr_cycles32() - t); }

static void print_hex(const uint8_t *b, int n)
{
	for (int i = 0; i < n; i++) link_printf("%02x", b[i]);
}

struct count {
	uint32_t captures, failed, sync, header, data, front_us, search_us;
};

static void decode(size_t n, uint32_t network_id, struct count *c)
{
	struct nr_packet p = {0};
	size_t from = 0;

	for (;;) {
		uint8_t out[256];
		uint32_t t = sdr_cycles32();
		const int found = nr_find(x, n, from, &p);
		const uint32_t find_us = us_since(t);

		c->search_us += find_us;
		if (found != 0) {
			return;
		}
		from = p.start + 200U;
		c->sync++;
		t = sdr_cycles32();
		if (nr_header(x, n, &p) != 0) continue;
		const uint32_t header_us = us_since(t);
		const unsigned int header_halves = p.halves;

		c->header++;
		t = sdr_cycles32();
		const int len = nr_data(x, n, &p, network_id, out);
		const uint32_t data_us = us_since(t);

		if (len > 0) c->data++;
		link_printf("packet type %d MCS%u %u subslots offset %d Hz sync %u%% | find %lu header %lu (%u) data %lu (%u, k %u) us | ",
			    p.header_len == 5U ? 1 : 2, p.mcs, p.subslots, (int)(p.cfo / 6.2831853f * NR_FS),
			    (unsigned int)(p.sync * 100.0f), (unsigned long)find_us, (unsigned long)header_us,
			    header_halves, (unsigned long)data_us, p.halves, p.k);
		print_hex(p.header, p.header_len);
		link_printf(" ");
		if (len > 0) print_hex(out, len);
		else link_printf("(%d)", len);
		link_printf("\n");
	}
}

static int memory(void)
{
	if (!ready) {
		if (x == NULL) {
			/* The free memory is in pieces of 61, 31 and 20 kB: the turbo decoder's buffer
			 * fits only into the first, so the samples have to go into the second. */
			void *first = internal(8U * (NR_K_MAX + 1U) * sizeof(int16_t));

			x = internal(NR_STREAM_MEMORY * sizeof(*x));
			heap_caps_free(first);
		}
		if (x == NULL || nr_init(internal) != 0) {
			link_printf("no memory: %u free, largest %u; restart the board\n",
				    (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
				    (unsigned int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
			return -ENOMEM;
		}
		ready = true;
	}
	return 0;
}

struct nr_ci *listen_memory(void) { return memory() == 0 ? x : NULL; }

int listen_tune(uint32_t channel)
{
	const uint32_t lo_khz = 450144U + channel * 864U + 4000U; /* TS 103 636-2 5.4.2; nr_front's 4 MHz */

	esp_sdr_fofs_khz = (int32_t)(lo_khz % 1000U);
	return esp_sdr_set_freq(lo_khz / 1000U);
}

void listen_untune(void) { esp_sdr_fofs_khz = 0; }

int listen_run(uint32_t channel, uint32_t seconds, uint32_t network_id)
{
	const int64_t end = sdr_uptime_ms() + (int64_t)seconds * 1000;
	struct count c = {0};
	int ret;

	ret = memory();
	if (ret != 0) return ret;
	ret = listen_tune(channel);
	while (ret == 0 && sdr_uptime_ms() < end && !link_pending()) {
		struct esp_sdr_rx_span span;
		size_t n = 0;

		if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RX_SPAN_MAX, 0, 0, NULL, NULL, &span) != 0) {
			c.failed++;
			continue;
		}
		c.captures++;
		const uint32_t t = sdr_cycles32();

		nr_front_reset();
		for (unsigned int s = 0; s < span.segs; s++) n = nr_front(span.seg[s].words, span.seg[s].count, x, SAMPLES);
		c.front_us += us_since(t);
		decode(n, network_id, &c);
		if (c.captures % 64U == 0U) sdr_sleep_ms(1);
	}
	link_printf("%lu captures (%lu failed), sync %lu, headers %lu, data %lu; on average for 2880 us: filter %lu us, search %lu us\n",
		    (unsigned long)c.captures, (unsigned long)c.failed, (unsigned long)c.sync, (unsigned long)c.header,
		    (unsigned long)c.data, (unsigned long)(c.front_us / MAX(c.captures, 1U)),
		    (unsigned long)(c.search_us / MAX(c.captures, 1U)));
	listen_untune();
	return ret;
}

#define ROUNDS 50U

static void bench_one(const char *name, const int16_t *v, size_t n, uint32_t network_id)
{
	static const char *const stages[NR_T_COUNT] = {"fft", "channel", "soft", "scramble", "unmatch", "turbo"};
	uint32_t find = 0, part[2] = {0}, worst = 0, good = 0;
	uint32_t times[2][NR_T_COUNT] = {0};
	unsigned int halves[2] = {0};
	struct nr_packet p = {0};
	uint8_t out[256];

	for (size_t i = 0; i < n; i++) x[i] = (struct nr_ci){(int16_t)(v[2U * i] * 2), (int16_t)(v[2U * i + 1U] * 2)};
	for (unsigned int r = 0; r <= ROUNDS; r++) { /* the first fills caches and tables: not counted */
		uint32_t t = sdr_cycles32(), used;

		if (nr_find(x, n, 0, &p) != 0) break;
		used = sdr_cycles32() - t;
		if (r != 0U) find += used;
		for (unsigned int k = 0; k < 2U; k++) {
			for (unsigned int s = 0; s < NR_T_COUNT; s++) nr_times[s] = 0;
			t = sdr_cycles32();
			const bool ok = k == 0U ? nr_header(x, n, &p) == 0 : nr_data(x, n, &p, network_id, out) > 0;

			used = sdr_cycles32() - t;
			halves[k] = p.halves;
			if (r == 0U) continue;
			part[k] += used;
			if (k == 1U) {
				good += ok;
				worst = MAX(worst, used);
			}
			for (unsigned int s = 0; s < NR_T_COUNT; s++) times[k][s] += nr_times[s];
		}
	}
	link_printf("%s: MCS%u %u subslots k %u: %lu of %u right; find in %u samples %lu us, data at most %lu us\n", name, p.mcs,
		    p.subslots, p.k, (unsigned long)good, ROUNDS, (unsigned int)n,
		    (unsigned long)sdr_cycles_to_us(find / ROUNDS), (unsigned long)sdr_cycles_to_us(worst));
	for (unsigned int k = 0; k < 2U; k++) {
		link_printf("  %s %lu us, %u half iterations:", k == 0U ? "header" : "data",
			    (unsigned long)sdr_cycles_to_us(part[k] / ROUNDS), halves[k]);
		for (unsigned int s = 0; s < NR_T_COUNT; s++) {
			link_printf(" %s %lu", stages[s], (unsigned long)sdr_cycles_to_us(times[k][s] / ROUNDS));
		}
		link_printf("\n");
	}
}

int listen_bench(uint32_t network_id)
{
	const int ret = memory();

	if (ret != 0) return ret;
	nr_clock = sdr_cycles32;
	bench_one("beacon", bench_beacon, sizeof(bench_beacon) / 4U, network_id);
	bench_one("poor signal", bench_poor, sizeof(bench_poor) / 4U, network_id);
	bench_one("clean", bench_clean, sizeof(bench_clean) / 4U, network_id);
	return 0;
}
