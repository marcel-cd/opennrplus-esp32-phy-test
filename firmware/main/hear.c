/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* stream: reception without gaps. The caller's core takes the radio's words and filters them;
 * the other one searches, decodes and prints. */
#include <stdio.h>

#include <esp_sdr/esp_sdr.h>

#include "link.h"
#include "listen.h"
#include "nr_stream.h"
#include "sdr_os.h"
#include "stream.h"

#define SHOWN 24 /* octets of a packet's data in its line */

static TaskHandle_t reader, caller;
static int64_t began_us, end_ms; /* began_us: the time of sample 0 */
static uint32_t id, reader_us, worst_us, units;
static volatile bool running;

static void begin(uint32_t cycle)
{
	/* The first word may be still to come. */
	const int32_t ago = (int32_t)(sdr_cycles32() - cycle) / 240;

	nr_stream_break();
	began_us = esp_timer_get_time() - ago - (int64_t)((uint64_t)nr_stream_made() * 1000U / 1728U);
}

static void words(const uint32_t *w, uint32_t count)
{
	nr_stream_put(w, count);
	xTaskNotifyGive(reader);
}

static bool more(void)
{
	return ++units % 64U != 0U || (sdr_uptime_ms() < end_ms && !link_pending());
}

static char *hex(char *to, const uint8_t *b, int n)
{
	static const char digit[] = "0123456789abcdef";

	for (int i = 0; i < n; i++) {
		*to++ = digit[b[i] >> 4];
		*to++ = digit[b[i] & 15U];
	}
	*to = '\0';
	return to;
}

static void print(const struct nr_packet *p, const uint8_t *out, int len, uint32_t at)
{
	/* The end of the last symbol on the air, to now. */
	const uint64_t last = (uint64_t)at + 360U * p->subslots - 32U;
	const uint32_t after = (uint32_t)(esp_timer_get_time() - began_us - (int64_t)(last * 1000U / 1728U));
	const uint32_t us = (uint32_t)((uint64_t)at * 1000U / 1728U);
	char text[2 * (10 + SHOWN) + 4], *to = hex(text, p->header, p->header_len);

	if (len > 0) worst_us = MAX(worst_us, after);
	*to++ = ' ';
	hex(to, out, NR_MAX(NR_MIN(len, SHOWN), 0));
	link_printf("%lu.%03lu type %d MCS%u %u subslots sync %u%% level %d len %d halves %u after %lu us | %s\n",
		    (unsigned long)(us / 1000U), (unsigned long)(us % 1000U), p->header_len == 5U ? 1 : 2, p->mcs, p->subslots,
		    (unsigned int)(p->sync * 100.0f), (int)p->level, len, p->halves, (unsigned long)after, text);
}

static void read_task(void *arg)
{
	static uint8_t out[256];

	(void)arg;
	while (running) {
		enum nr_stream_step s;

		(void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
		const uint32_t t = sdr_cycles32();

		do {
			struct nr_packet p;
			uint32_t at;
			int len;

			s = nr_stream_next(id, &p, out, &len, &at);
			if (s == NR_STREAM_PACKET) print(&p, out, len, at);
			if (s == NR_STREAM_START) {
				const uint32_t us = (uint32_t)((uint64_t)at * 1000U / 1728U);

				link_printf("%lu.%03lu no header: sync %u%% level %d\n", (unsigned long)(us / 1000U),
					    (unsigned long)(us % 1000U), (unsigned int)(p.sync * 100.0f), (int)p.level);
			}
		} while (s != NR_STREAM_WAIT);
		reader_us += sdr_cycles_to_us(sdr_cycles32() - t);
	}
	xTaskNotifyGive(caller);
	vTaskDelete(NULL);
}

int hear_run(uint32_t channel, uint32_t seconds, uint32_t network_id)
{
	static const struct stream_user user = {begin, words, more, NULL};
	struct stream_stats s;
	struct nr_ci *memory = listen_memory();
	int ret = memory == NULL ? -ENOMEM : listen_tune(channel);

	if (ret != 0) return ret;
	/* Once for nothing: the filter's code comes from flash the first time, too slowly for the radio. */
	nr_stream_init(memory);
	nr_stream_put((const uint32_t *)(const void *)&memory[NR_STREAM_RING], STREAM_UNIT);
	nr_stream_init(memory);
	id = network_id;
	reader_us = worst_us = units = 0;
	end_ms = sdr_uptime_ms() + (int64_t)seconds * 1000;
	caller = xTaskGetCurrentTaskHandle();
	running = true;
	if (xTaskCreatePinnedToCore(read_task, "read", 6144, NULL, 5, &reader, 1 - xPortGetCoreID()) != pdPASS) return -ENOMEM;
	ret = stream_run(&user, &s);
	running = false;
	(void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	listen_untune();
	const uint32_t ms = nr_stream_made() / 1728U;

	link_printf("%lu ms without gaps but %lu breaks (reason %lu, unit %lu); latest switch %lu words; radio core busy %lu.%lu%%, decoder %lu.%lu%%\n",
		    (unsigned long)ms, (unsigned long)s.breaks, (unsigned long)s.why, (unsigned long)s.when, (unsigned long)s.late, (unsigned long)(s.busy / 10U),
		    (unsigned long)(s.busy % 10U), (unsigned long)(reader_us / MAX(ms, 1U) / 10U),
		    (unsigned long)(reader_us / MAX(ms, 1U) % 10U));
	link_printf("starts %lu, headers %lu, data %lu, decoder too slow %lu; at most %lu us from a packet's end to its data\n",
		    (unsigned long)nr_stream_count.sync, (unsigned long)nr_stream_count.header,
		    (unsigned long)nr_stream_count.data, (unsigned long)nr_stream_count.lost, (unsigned long)worst_us);
	return ret;
}
