/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * nrplus_rx: raw samples of a DECT NR+ channel, for the decoder on the PC (pc/).
 *
 *   tune <MHz>            set the LO; says whether the PLL is in its range
 *   sweep <from> <to>     the same for every MHz of a range
 *   gain <index>          -1: automatic; else the radio's gain index
 *   grab                  one capture of 2.88 ms, sent at once
 *   wait <x10> <seconds>  captures until a burst is x10 / 10 times the median power, then sends it
 *   ppb <number>          crystal correction, positive when the crystal runs fast
 *   listen <channel> <seconds> [network ID]   decode on the chip
 *   stream <channel> <seconds> [network ID]   the same without gaps, on both cores
 *   answer <channel> <seconds> <network ID>   when a router's answer to each packet would be ready; nothing is sent
 *   check                 the vector loops against the C ones
 *   build                 times of the packet builder; nothing is sent
 *   send <channel> <packets> <mcs>   test packets at the lowest power; only with `make build-send`
 *   quiet <channel>       what send does before its first packet: listens; only with `make build-send`
 *   bench <network ID>    times of the decoder's stages, on recorded packets
 *
 * Every answer ends with a line "ok" or "error <number>".
 */
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>

#include "answer.h"
#include "check.h"
#include "link.h"
#include "listen.h"
#include "sdr_os.h"
#ifdef NRPLUS_SEND
#include "send.h"
#endif
#include "trigger.h"

static int capture(struct esp_sdr_rx_span *span)
{
	int ret = -EIO;

	/* -EIO: a bank switch came late; the next try is a new capture. */
	for (int i = 0; i < 5 && ret == -EIO; i++) {
		ret = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RX_SPAN_MAX, 0, 0, NULL, NULL, span);
	}
	return ret;
}

static int cmd_sweep(uint32_t from, uint32_t to)
{
	const uint32_t back = esp_sdr_get_freq();

	for (uint32_t mhz = from; mhz <= to; mhz++) {
		const int ret = esp_sdr_set_freq(mhz);

		link_printf("%lu %s\n", (unsigned long)mhz, ret == 0 ? "in range" : ret == -ERANGE ? "OUT" : "failed");
	}
	return esp_sdr_set_freq(back);
}

static int cmd_wait(uint32_t x10, uint32_t seconds)
{
	const int64_t end = sdr_uptime_ms() + (int64_t)seconds * 1000;
	struct trigger_result best = {0}, t = {0};
	struct esp_sdr_rx_span span;
	uint32_t runs = 0, failed = 0;

	while (sdr_uptime_ms() < end && !link_pending()) {
		if (capture(&span) != 0) {
			failed++;
			sdr_sleep_ms(1);
			continue;
		}
		runs++;
		trigger_measure(&span, &t);
		/* Rise in the first half: a packet of 2 subslots is whole in the capture. */
		if ((uint64_t)t.peak * 10U >= (uint64_t)t.median * x10 && t.rise > 0U && t.rise < TRIG_BLOCKS / 2U) {
			link_printf("burst: median %lu peak %lu block %u after %lu captures, %lu failed\n",
				    (unsigned long)t.median, (unsigned long)t.peak, t.rise,
				    (unsigned long)runs, (unsigned long)failed);
			link_send(&span, esp_sdr_get_freq());
			return 0;
		}
		if (t.peak > best.peak) best = t;
		if (runs % 64U == 0U) sdr_sleep_ms(1); /* the idle task of this core */
	}
	link_printf("nothing: %lu captures, %lu failed, best median %lu peak %lu\n", (unsigned long)runs,
		    (unsigned long)failed, (unsigned long)best.median, (unsigned long)best.peak);
	return -ETIMEDOUT;
}

static int run(char *line)
{
	char *save, *w[7];

	for (int i = 0; i < 7; i++) w[i] = strtok_r(i == 0 ? line : NULL, " ", &save);
	const long a = w[1] ? atol(w[1]) : 0, b = w[2] ? atol(w[2]) : 0;
	struct esp_sdr_rx_span span;
	int ret;

	if (w[0] == NULL) return -EINVAL;
	if (!strcmp(w[0], "tune") && w[1]) return esp_sdr_set_freq((uint32_t)a);
	if (!strcmp(w[0], "sweep") && w[2]) return cmd_sweep((uint32_t)a, (uint32_t)b);
	if (!strcmp(w[0], "gain") && w[1]) return esp_sdr_rx_set_gain((int)a);
	if (!strcmp(w[0], "wait") && w[2]) return cmd_wait((uint32_t)a, (uint32_t)b);
	if (!strcmp(w[0], "ppb") && w[1]) return esp_sdr_set_freq_corr_ppb((int32_t)a);
	if (!strcmp(w[0], "listen") && w[2]) {
		return listen_run((uint32_t)a, (uint32_t)b, w[3] ? (uint32_t)strtoul(w[3], NULL, 0) : 0U);
	}
	if (!strcmp(w[0], "stream") && w[2]) {
		return hear_run((uint32_t)a, (uint32_t)b, w[3] ? (uint32_t)strtoul(w[3], NULL, 0) : 0U);
	}
	if (!strcmp(w[0], "follow") && w[3]) return follow_run((uint32_t)a, (uint32_t)b, (uint32_t)strtoul(w[3], NULL, 0));
	if (!strcmp(w[0], "answer") && w[3]) return answer_run((uint32_t)a, (uint32_t)b, (uint32_t)strtoul(w[3], NULL, 0));
	if (!strcmp(w[0], "check")) return check_kernels();
	if (!strcmp(w[0], "build")) return time_build();
#ifdef NRPLUS_SEND
	if (!strcmp(w[0], "quiet") && w[1]) return send_quiet((uint32_t)a);
	if (!strcmp(w[0], "send") && w[3]) return send_run((uint32_t)a, (uint32_t)b, (uint32_t)atol(w[3]), w[4] ? (uint32_t)atol(w[4]) : 0U);
	if (!strcmp(w[0], "uplink") && w[4]) {
		return uplink_run((uint32_t)a, (uint32_t)b, (uint32_t)atol(w[3]), (uint32_t)atol(w[4]), w[5] ? (int32_t)atol(w[5]) : 3000);
	}
	if (!strcmp(w[0], "ping") && w[5]) {
		return ping_run((uint32_t)a, (uint32_t)b, (uint32_t)atol(w[3]), (uint32_t)atol(w[4]), (uint32_t)atol(w[5]),
				w[6] ? (uint32_t)atol(w[6]) : 5000U);
	}
#endif
	if (!strcmp(w[0], "bench") && w[1]) return listen_bench((uint32_t)strtoul(w[1], NULL, 0));
	if (!strcmp(w[0], "grab")) {
		ret = capture(&span);
		if (ret == 0) link_send(&span, esp_sdr_get_freq());
		return ret;
	}
	return -EINVAL;
}

static void radio_task(void *arg)
{
	char line[64];

	(void)arg;
	const int ret = esp_sdr_init();

#ifdef NRPLUS_SEND
	link_printf("nrplus_rx: CAN SEND, radio %d\n", ret);
#else
	link_printf("nrplus_rx: receive only, radio %d\n", ret);
#endif
	for (;;) {
		link_line(line, sizeof(line));
		const int rc = run(line);

		if (rc == 0) link_printf("ok\n");
		else link_printf("error %d\n", rc);
	}
}

void app_main(void)
{
	sdr_os_init();
	link_init();
	xTaskCreatePinnedToCore(radio_task, "radio", 8192, NULL, 5, NULL, 1);
}
