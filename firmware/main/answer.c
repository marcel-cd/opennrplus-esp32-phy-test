/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * answer: whether a router's answer to a child would be ready in time, on the packets of others. Nothing is sent, the
 * words stay in memory; the oscillator goes to the sending frequency and back, in the receiver.
 *
 *   before        the answer without its header, at 4 MS/s; the banks' borders
 *   core 0        reads the packet's header, writes the answer's; decodes; then fills banks 2 and 3
 *   core 1        takes the words until the packet's end; tunes; fills bank 1
 *
 * Times are from the packet's end on the air: the end of its last subslot, a guard interval after its last symbol.
 */
#include <string.h>

#include <esp_sdr/esp_sdr.h>

#include "answer.h"
#include "esp_sdr_priv.h"
#include "link.h"
#include "listen.h"
#include "nr_build.h"
#include "nr_up.h"
#include "sdr_os.h"
#include "stream.h"

#define MCS       3U
#define SUBSLOTS  4U
#define SAMPLES   (360U * SUBSLOTS)
#define GUARD     32U  /* samples of guard interval at a packet's end */
#define SETTLE_US 125U /* the node's (radio.c) */
#define PAUSE_US  1250 /* 6 subslots */
#define ARM_US    10   /* the filters' run-in, 5.1 us, and the driver's wait for the exact cycle */
#define KEPT      (NR_BUILD_DATA + 80U) /* samples of the answer that change with its header, and the filter's length */
#define COUNT_MAX 100U

enum when { STOPPED, FILTERED, TUNED, BANK1, DECODED, BANK2, BANK3, TIMES };

static const char *const names[TIMES] = {"words in", "filtered", "tuned", "bank 1", "decoded", "bank 2", "bank 3"};
static uint32_t *const banks[3] = {__esp_sdr_bank_start, __esp_sdr_bank1_start, __esp_sdr_bank0_start};
static struct nr_ci x[KEPT] __attribute__((aligned(16))); /* the answer's beginning at 1.728 MS/s */
static struct nr_ci *middle; /* all of it at 4 MS/s */
static size_t samples;
static struct nr_up_plan plan;
static struct nr_build b;
static uint8_t header[10], data[256];

static TaskHandle_t reader, caller;
static volatile uint32_t stop;
static volatile bool running, bank1, done;
static uint32_t base, packet_end, id, header_us, read_n; /* base: the cycle of sample 0 */
static int64_t end_ms;
static struct nr_packet got;
static int got_len;
static uint32_t at_cycle[TIMES];
static int32_t times[COUNT_MAX][TIMES];
static uint8_t halves[COUNT_MAX];

/* Each core has a cycle counter of its own: the reader's times go through the common clock to core 1's (1 us). */
static uint32_t clock_less; /* core 1's cycles less the clock's */

static void now(enum when w)
{
	at_cycle[w] = xPortGetCoreID() == 1 ? sdr_cycles32() : (uint32_t)esp_timer_get_time() * 240U + clock_less;
}

static uint32_t cycle_of(uint32_t sample) { return base + (uint32_t)((uint64_t)sample * 10000U / 72U); }

static void begin(uint32_t cycle)
{
	nr_stream_break();
	base = cycle - (uint32_t)((uint64_t)nr_stream_made() * 10000U / 72U);
}

static void words(const uint32_t *w, uint32_t count)
{
	if (stop != 0U && (int32_t)(sdr_cycles32() - stop) >= 0) now(STOPPED);
	nr_stream_put(w, count);
	now(FILTERED);
	xTaskNotifyGive(reader);
}

static bool more(void) { return !done && sdr_uptime_ms() < end_ms && !link_pending(); }

/* The answer's header says whom it is for, and which packet it confirms: known only now. */
static void write_header(const struct nr_packet *p)
{
	const uint32_t t = sdr_cycles32();

	header[5] = p->header[2]; /* the sender's Short RD ID */
	header[6] = p->header[3];
	header[7] = p->header[7];
	nr_build_header(&b, x);
	(void)nr_up_middle(x, samples, NR_BUILD_HEADER, NR_BUILD_DATA, middle);
	header_us = sdr_cycles_to_us(sdr_cycles32() - t);
}

static void read_task(void *arg)
{
	static uint8_t out[256];
	uint32_t start = 0;

	(void)arg;
	while (running) {
		enum nr_stream_step s;

		(void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
		if (done) continue;
		do {
			struct nr_packet p;
			uint32_t at;
			int len = 0;

			s = nr_stream_next(id, &p, out, &len, &at);
			if (s == NR_STREAM_PACKET) {
				read_n++;
				if (stop == 0U) continue;
				now(DECODED);
				got = p;
				got_len = len;
				done = true;
				while (!bank1 && running) {
				}
				nr_up_from(middle, plan.begin[1], banks[1], plan.made[1]);
				now(BANK2);
				nr_up_from(middle, plan.begin[2], banks[2], plan.made[2]);
				now(BANK3);
				xTaskNotifyGive(caller);
				break;
			}
			if (s == NR_STREAM_WAIT && stop == 0U && nr_stream_arriving(&p, &start) && p.header_len == 10U && p.mcs == MCS &&
			    p.subslots == SUBSLOTS) {
				packet_end = cycle_of(start + SAMPLES);
				/* + 12: what the decoder reads on, and the filter's length */
				stop = cycle_of(start + SAMPLES - GUARD + 12U) | 1U;
				write_header(&p);
				s = NR_STREAM_AGAIN;
			}
		} while (s != NR_STREAM_WAIT);
	}
	xTaskNotifyGive(caller);
	vTaskDelete(NULL);
}

/* The banks against the packet converted in one go: words that differ. */
static uint32_t compare(struct nr_ci *memory)
{
	uint32_t *part = (uint32_t *)(void *)&memory[SAMPLES]; /* behind the packet */
	uint32_t wrong = 0;

	(void)nr_build(&b, memory);
	nr_up_start(memory, samples);
	for (size_t k = 0; k < 3U; k++) {
		for (size_t w = 0; w < plan.made[k]; w += NR_UP_UNIT * 20U) {
			const size_t n = NR_MIN(plan.made[k] - w, NR_UP_UNIT * 20U);

			nr_up_next(part, n);
			for (size_t i = 0; i < n; i++) wrong += part[i] != banks[k][w + i];
		}
	}
	return wrong;
}

/* memory: the stream's, at rest now. */
static int prepare(struct nr_ci *memory)
{
	b = (struct nr_build){.header = header, .header_len = 10U, .mcs = MCS, .subslots = SUBSLOTS, .data = data,
			      .len = nr_octets(MCS, SUBSLOTS), .network_id = id};
	for (unsigned int i = 0; i < sizeof(data); i++) data[i] = (uint8_t)(37U * i);
	header[0] = SUBSLOTS - 1U;
	header[4] = MCS;
	samples = nr_build(&b, memory);
	memcpy(x, memory, sizeof(x));
	if (middle == NULL) middle = heap_caps_aligned_alloc(16, nr_up_middle(memory, samples, 0, 0, NULL) * sizeof(*middle), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	if (middle == NULL) return -ENOMEM;
	(void)nr_up_middle(memory, samples, 0, samples, middle);
	return nr_up_plan(memory, samples, &plan);
}

static void print(uint32_t n)
{
	uint32_t in_time = 0, one = 0;

	for (unsigned int w = 0; w < TIMES; w++) {
		int32_t v[COUNT_MAX];

		for (uint32_t i = 0; i < n; i++) {
			uint32_t k = i;

			for (; k > 0U && v[k - 1U] > times[i][w]; k--) v[k] = v[k - 1U];
			v[k] = times[i][w];
		}
		link_printf("%s: median %ld, least %ld, most %ld us\n", names[w], (long)v[n / 2U], (long)v[0], (long)v[n - 1U]);
	}
	for (uint32_t i = 0; i < n; i++) {
		in_time += MAX(times[i][DECODED], times[i][BANK1]) <= PAUSE_US - ARM_US && times[i][BANK2] <= PAUSE_US + (int)(plan.counts[0] / 40U) - ARM_US;
		one += halves[i] == 1U;
		if (halves[i] != 1U) link_printf("%u half iterations: decoded %ld us\n", halves[i], (long)times[i][DECODED]);
	}
	link_printf("%lu answers, %lu in time (%d us); %lu with one half iteration\n", (unsigned long)n, (unsigned long)in_time, PAUSE_US, (unsigned long)one);
}

int answer_run(uint32_t channel, uint32_t seconds, uint32_t network_id)
{
	static const struct stream_user user = {begin, words, more, &stop};
	struct nr_ci *memory = listen_memory();
	struct stream_stats stats;
	uint32_t n = 0, bad = 0, wrong = 0, breaks = 0;
	int ret = memory == NULL ? -ENOMEM : 0;

	id = network_id;
	if (ret == 0) ret = prepare(memory);
	if (ret != 0) return ret;
	/* Both frequencies once the slow way; the driver keeps them (radio.c). */
	esp_sdr_fastlock_reset();
	esp_sdr_fastlock_set_settle(3000U);
	esp_sdr_fastlock_enable(1);
	ret = listen_tune(channel);
	const uint32_t mhz = esp_sdr_get_freq();

	if (ret == 0) ret = esp_sdr_set_freq(mhz - 4U);
	if (ret == 0) ret = esp_sdr_set_freq(mhz);
	esp_sdr_fastlock_set_settle(SETTLE_US);
	nr_stream_init(memory);
	nr_stream_put((const uint32_t *)(const void *)&memory[NR_STREAM_RING], STREAM_UNIT); /* the code into the cache */
	end_ms = sdr_uptime_ms() + (int64_t)seconds * 1000;
	caller = xTaskGetCurrentTaskHandle();
	read_n = 0;
	const int64_t us = esp_timer_get_time();

	clock_less = sdr_cycles32() - (uint32_t)us * 240U;
	running = done = true; /* the reader waits */
	if (xTaskCreatePinnedToCore(read_task, "read", 4608, NULL, 18, &reader, 1 - xPortGetCoreID()) != pdPASS) return -ENOMEM;
	while (ret == 0 && n < COUNT_MAX && sdr_uptime_ms() < end_ms && !link_pending()) {
		nr_stream_init(memory);
		stop = 0;
		bank1 = false;
		done = false;
		ret = stream_run(&user, &stats);
		breaks += stats.breaks;
		if (ret != 0 || stop == 0U) break;
		ret = esp_sdr_set_freq(mhz - 4U);
		now(TUNED);
		nr_up_from(middle, plan.begin[0], banks[0], plan.made[0]);
		now(BANK1);
		bank1 = true;
		(void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
		if (!done) { /* a break in the reception */
			bad++;
		} else if (got_len <= 0) {
			bad++;
		} else {
			for (unsigned int w = 0; w < TIMES; w++) times[n][w] = (int32_t)(at_cycle[w] - packet_end) / 240;
			halves[n++] = got.halves;
			wrong += compare(memory);
		}
		done = true;
		sdr_sleep_ms(2);
		if (ret == 0) ret = esp_sdr_set_freq(mhz);
	}
	running = false;
	bank1 = true;
	(void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	listen_untune();
	esp_sdr_fastlock_reset();
	link_printf("%lu packets read, %lu not whole, %lu breaks; the answer's header made in %lu us; banks %u %u %u words, %lu wrong\n",
		    (unsigned long)read_n, (unsigned long)bad, (unsigned long)breaks, (unsigned long)header_us, (unsigned int)plan.made[0],
		    (unsigned int)plan.made[1], (unsigned int)plan.made[2], (unsigned long)wrong);
	if (n != 0U) print(n);
	return ret;
}
