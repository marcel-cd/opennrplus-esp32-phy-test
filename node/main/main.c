/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* An app's node of OpenNR+ on an ESP32-S3: joins the network by itself, sends a reading every REPORT_S. Commands on
 * the console: status, trace, gain <n>, ignore [short IDs], only <short ID>, route <0|1> (from the next restart: may it become a router
 * when its parent asks), start, stop, leave. */
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

#include <onrp/node_id.h>
#include <onrp/node_join.h>
#include <onrp/node_zephyr.h>

#include "freertos/idf_additions.h"
#include <esp_sdr/esp_sdr_tx.h>

#include "levels.h"
#include "link.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "radio.h"

LOG_MODULE_REGISTER(app, 3);

#define REPORT_S 30

static struct onrp_node *node;
static uint32_t sent, delivered;
static uint8_t may_route;

static void report(struct k_work *w);
static K_WORK_DELAYABLE_DEFINE(report_work, report);

static void report(struct k_work *w)
{
	struct onrp_node_status st;
	uint8_t reading[4];

	(void)w;
	if (onrp_node_status(node, &st) == 0 && st.linked) {
		sys_put_le32(++sent, reading);
		LOG_INF("reading %lu: %d", (unsigned long)sent,
			onrp_node_send(node, ONRP_NODE_BACKEND, ONRP_NODE_ENDPOINT_APP, ONRP_NODE_QOS_1, reading, sizeof(reading)));
	}
	(void)k_work_reschedule(&report_work, K_SECONDS(REPORT_S));
}

static void on_link(void *user, enum onrp_node_link state) { (void)user; LOG_INF("link %d", state); }

static void on_parent(void *user, const struct onrp_node_parent *p)
{
	(void)user;
	LOG_INF("parent %08lx on %u, %d dBm, cost %u", (unsigned long)p->long_id, p->channel, p->rssi_dbm, p->cost);
}

static void on_sent(void *user, int handle, bool ok)
{
	(void)user;
	delivered += ok;
	LOG_INF("message %d %s", handle, ok ? "delivered" : "given up");
}

static void on_joined(void *user, int result) { (void)user; LOG_INF("join ended: %d", result); }

static int on_route(void *user) { (void)user; return 0; }

static void on_role(void *user, bool routing) { (void)user; LOG_INF("%s", routing ? "a router now" : "no router any more"); }

static void on_child(void *user, const struct onrp_node_child *c) { (void)user; LOG_INF("child %08lx%s: event %u", (unsigned long)c->long_id, c->routes ? ", a router" : "", c->event); }

static const struct onrp_node_hooks hooks = {.before_route = on_route, .role = on_role, .child = on_child, .link = on_link, .parent = on_parent, .sent = on_sent, .joined = on_joined};

static void status(void)
{
	const struct radio_count *c = &radio_count;
	struct onrp_node_status st = {0};

	(void)onrp_node_status(node, &st);
	link_printf("linked %d, network %08lx; readings %lu, delivered %lu\n", st.linked, (unsigned long)st.network_id, (unsigned long)sent,
		    (unsigned long)delivered);
	link_printf("receptions %lu, packets %lu, wrong %lu, for others %lu, breaks %lu; packets sent %lu; late %lu, busy %lu, failed %lu, dropped %lu\n",
		    (unsigned long)c->rx, (unsigned long)c->packets, (unsigned long)c->bad, (unsigned long)c->others, (unsigned long)c->breaks,
		    (unsigned long)c->tx, (unsigned long)c->late, (unsigned long)c->busy, (unsigned long)c->failed, (unsigned long)c->dropped);
	link_printf("measurements: last break %lu, load %lu of 1000\n", (unsigned long)c->why, (unsigned long)c->busy_rssi);
	link_printf("not readable %lu, the last at %ld dBm; the loudest packet %ld dBm\n", (unsigned long)c->unread, (long)c->unread_dbm, (long)c->loudest_dbm);
	link_printf("%s; children %u, parent %08lx on %u; id %08lx, short %04x\n", st.routing ? "router" : may_route ? "may route" : "no router", st.children,
		    (unsigned long)st.parent, st.channel, (unsigned long)st.long_id, phy_short_id());
	link_printf("answers: asked %lu, sent %lu; not built %lu, wrong data %lu, too late %lu, another header %lu; decoded at most %ld us after the packet, least left %ld us\n",
		    (unsigned long)c->asked, (unsigned long)c->answered, (unsigned long)c->not_built, (unsigned long)c->wrong, (unsigned long)c->too_late,
		    (unsigned long)c->other_header, (long)c->decoded_us, (long)c->spare_us);
	link_printf("built ahead %lu, a step at most %lu us; first sample at most %ld us after the start; free %u internal, %u external\n",
		    (unsigned long)c->built, (unsigned long)c->build_us, (long)c->open_late_us, (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		    (unsigned int)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
#if ONRP_NODE_MACS > 1
	link_printf("the two sides: overlaps %lu, full %lu, stray %lu\n", (unsigned long)node->mux.stats.overlaps, (unsigned long)node->mux.stats.full,
		    (unsigned long)node->mux.stats.stray);
#endif
}

static void route_store(bool save)
{
	nvs_handle_t h;

	if (nvs_open("bench", NVS_READWRITE, &h) != ESP_OK) return;
	if (save) (void)nvs_set_u8(h, "route", may_route);
	else (void)nvs_get_u8(h, "route", &may_route);
	(void)nvs_commit(h);
	nvs_close(h);
	link_printf("%s\n", may_route ? "may route" : "no router");
}

/* Kept over a restart: opening the serial port is one. */
static void ignore_store(bool save)
{
	uint16_t ids[RADIO_IGNORED] = {0};
	size_t size = sizeof(ids);
	nvs_handle_t h;

	if (nvs_open("bench", NVS_READWRITE, &h) != ESP_OK) return;
	if (save) {
		for (size_t i = 0; i < RADIO_IGNORED; i++) ids[i] = radio_ignored[i];
		(void)nvs_set_blob(h, "ignored", ids, sizeof(ids));
		(void)nvs_commit(h);
	} else if (nvs_get_blob(h, "ignored", ids, &size) == ESP_OK) {
		for (size_t i = 0; i < RADIO_IGNORED; i++) radio_ignored[i] = ids[i];
		link_printf("not heard: %04x %04x %04x %04x\n", ids[0], ids[1], ids[2], ids[3]);
	}
	nvs_close(h);
}

/* "1a2b 3c4d": the senders not heard from now on; "": every one is. */
static void ignore(const char *list)
{
	char *next;

	for (size_t i = 0; i < RADIO_IGNORED; i++, list = next) {
		radio_ignored[i] = (uint16_t)strtoul(list, &next, 16);
		link_printf("%04x ", radio_ignored[i]);
	}
	link_printf("not heard\n");
	ignore_store(true);
}

static void commands(void)
{
	char line[64];

	for (;;) {
		link_line(line, sizeof(line));
		if (!strcmp(line, "status")) status();
		else if (!strcmp(line, "trace")) radio_trace();
		else if (!strcmp(line, "heard")) radio_heard_print();
		else if (!strncmp(line, "levels ", 7)) levels(line + 7);
		else if (!strncmp(line, "power ", 6)) (void)esp_sdr_tx_set_gain(MIN(MAX(atoi(line + 6), 0), RADIO_POWER_STEP));
		else if (!strncmp(line, "gain ", 5)) radio_gain = atoi(line + 5);
		else if (!strncmp(line, "ignore", 6)) ignore(line + 6);
		else if (!strncmp(line, "only ", 5)) link_printf("only %04x heard\n", radio_only = (uint16_t)strtoul(line + 5, NULL, 16));
		else if (!strncmp(line, "route ", 6)) {
			may_route = line[6] == '1';
			route_store(true);
		} else if (!strcmp(line, "start")) link_printf("%d\n", onrp_node_start(node));
		else if (!strcmp(line, "stop")) link_printf("%d\n", onrp_node_stop(node));
		else if (!strcmp(line, "leave")) link_printf("%d\n", onrp_node_leave(node));
		else link_printf("status, trace, heard, levels <channel> <ms>, gain <n>, ignore [short IDs], only <short ID>, route <0|1>, start, stop, leave\n");
	}
}

static void app(void *arg)
{
	struct onrp_node_cfg cfg = {.role = ONRP_NODE_ROLE_NODE, .hw_model = CONFIG_ONRP_NODE_HW_MODEL, .hooks = &hooks};

	(void)arg;
	link_init();
	vTaskDelay(2); /* the main task is gone then */
	int ret = radio_start();

	link_printf("OpenNR+ node on an ESP32-S3: radio %d, sends at step %d of 17\n", ret, RADIO_POWER_STEP);
	node = heap_caps_calloc(1, sizeof(*node), MALLOC_CAP_SPIRAM);
	if (ret == 0 && node != NULL) {
		shim_start();
		(void)nvs_flash_init(); /* the node does it later; the setting is needed before */
		route_store(false);
		cfg.may_route = may_route != 0U;
		radio_answers_of(node);
		ret = onrp_node_init(node, &cfg);
		ignore_store(false);
		ret = ret != 0 ? ret : onrp_node_start(node);
		link_printf("node: %d\n", ret);
		(void)k_work_reschedule(&report_work, K_SECONDS(REPORT_S));
	}
	commands();
}

/* Its own task, for a stack in the external memory: the main task's goes back to the heap for the decoder. */
void app_main(void)
{
	sdr_os_init();
	(void)xTaskCreatePinnedToCoreWithCaps(app, "app", 10240, NULL, 5, NULL, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}
