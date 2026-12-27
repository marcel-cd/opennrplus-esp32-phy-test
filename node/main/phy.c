/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* OpenNR+'s radio interface (<onrp/phy/port.h>): the operations the MAC plans, the events it gets. radio.h.
 * The node on Zephyr asks for its radio by onrp_phy_nrf91(): here it gets this one. */
#include <errno.h>
#include <string.h>

#include <onrp/phy/nrf91.h>

#include "freertos/idf_additions.h"
#include "radio.h"

#define OPS    RADIO_OPS
#define EVENTS 16U

static EXT_RAM_BSS_ATTR struct radio_op ops[OPS];
static bool used[OPS];
static struct { struct radio_head op; bool on, cancel; } taken;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

static QueueHandle_t events;
static struct onrp_phy phy;
static uint32_t network;
static uint16_t short_id, carrier;
static enum onrp_phy_profile profile;
static struct phy_responder responder;

#define US(n) ((uint32_t)ONRP_PHY_US_TO_TICKS(n))
#define TIMING {.lead = {US(RADIO_LEAD_TX_US), US(RADIO_LEAD_RX_US), US(RADIO_LEAD_RX_US)}, .gap = US(RADIO_GAP_US)}

static const struct onrp_phy_caps caps = {
	.release = 2, .mu = 1, .beta = 1, .mcs_max = 3, .spatial_streams = 1, .harq_processes = 4,
	.harq_delay = ONRP_PHY_HARQ_DELAY_MAX, .harq_soft_buf = 4096, .band_count = 1,
	/* Power class IV: 10 dBm (TS 103 636-2 Table 6.2.1-1); what the board really sends is not measured. */
	.band = {{.number = 1, .carrier_min = RADIO_CHANNEL_MIN, .carrier_max = RADIO_CHANNEL_MAX, .power_class = 3, .tx_power_max_dbm = 10}},
	.harq_budget = US(100), .timing = {TIMING, TIMING, TIMING}, .valid = true, .timing_valid = true,
};

/* ---- For the radio's task ---- */

static int earliest(void)
{
	int best = -1;

	for (unsigned int i = 0; i < OPS; i++) {
		if (used[i] && (best < 0 || ops[i].start < ops[best].start)) best = (int)i;
	}
	return best;
}

bool phy_next(struct radio_op *op, bool take)
{
	portENTER_CRITICAL(&mux);
	const int i = earliest();

	if (i >= 0) {
		*op = ops[i];
		if (take) {
			used[i] = false;
			taken.op = (struct radio_head){op->type, op->handle, op->start, op->end};
			taken.on = true;
			taken.cancel = false;
		}
	}
	portEXIT_CRITICAL(&mux);
	return i >= 0;
}

/* Before a packet: the banks filled, the oscillator, the transmitter's 0.45 ms; listening first takes more. */
#define NEEDS_RX  (300LL * RADIO_CYCLES_US)
#define NEEDS_TX  (1050LL * RADIO_CYCLES_US)
#define NEEDS_LBT (1700LL * RADIO_CYCLES_US)

int64_t phy_next_needs(void)
{
	portENTER_CRITICAL(&mux);
	const int i = earliest();
	const uint64_t t = i >= 0 ? ops[i].start : 0U;
	const int64_t needs = i < 0 || ops[i].type != RADIO_TX ? NEEDS_RX : ops[i].tx.lbt ? NEEDS_LBT : NEEDS_TX;

	portEXIT_CRITICAL(&mux);
	return i >= 0 ? radio_cycles(t) - needs : INT64_MAX;
}

unsigned int phy_heads(struct radio_head *h, unsigned int most)
{
	unsigned int n = 0;

	portENTER_CRITICAL(&mux);
	if (taken.on) h[n++] = taken.op;
	for (unsigned int i = 0; i < OPS && n < most; i++) {
		if (used[i]) h[n++] = (struct radio_head){ops[i].type, ops[i].handle, ops[i].start, ops[i].end};
	}
	portEXIT_CRITICAL(&mux);
	return n;
}

uint16_t phy_next_channel(void)
{
	portENTER_CRITICAL(&mux);
	const int i = earliest();
	const uint16_t channel = i >= 0 ? ops[i].channel : 0U;

	portEXIT_CRITICAL(&mux);
	return channel;
}

bool phy_op(uint32_t handle, struct radio_op *op)
{
	bool found = false;

	portENTER_CRITICAL(&mux);
	for (unsigned int i = 0; i < OPS && !found; i++) {
		if (!used[i] || ops[i].type != RADIO_TX || ops[i].handle != handle) continue;
		*op = ops[i];
		found = true;
	}
	portEXIT_CRITICAL(&mux);
	return found;
}

uint32_t phy_network(void) { return network; }
uint16_t phy_short_id(void) { return short_id; }
struct onrp_phy *phy_self(void) { return &phy; }

struct phy_responder phy_responder(void)
{
	portENTER_CRITICAL(&mux);
	const struct phy_responder r = responder;

	portEXIT_CRITICAL(&mux);
	return r;
}

bool phy_canceled(void) { return __atomic_load_n(&taken.cancel, __ATOMIC_RELAXED); }

void phy_event(struct onrp_phy_evt *e)
{
	e->time = radio_ticks(radio_now_cycles());
	/* Only the reader may lose one: an operation's end always gets its place. */
	if (xQueueSend(events, e, e->type == ONRP_PHY_EVT_OP_DONE ? pdMS_TO_TICKS(500) : 0) != pdTRUE) radio_count.dropped++;
}

static void done(uint32_t handle, enum onrp_phy_result result)
{
	struct onrp_phy_evt *e = heap_caps_calloc(1, sizeof(*e), MALLOC_CAP_8BIT);

	if (e == NULL) return;
	e->type = ONRP_PHY_EVT_OP_DONE;
	e->handle = handle;
	e->result = (uint8_t)result;
	phy_event(e);
	heap_caps_free(e);
}

void phy_done(uint32_t handle, enum onrp_phy_result result)
{
	portENTER_CRITICAL(&mux);
	if (taken.op.handle == handle) taken.on = false; /* a reception may end when the next operation is on already */
	portEXIT_CRITICAL(&mux);
	done(handle, result);
}

/* ---- The interface ---- */

static int add(const struct radio_op *op)
{
	int ret = -ENOBUFS;

	if (op->channel < RADIO_CHANNEL_MIN || op->channel > RADIO_CHANNEL_MAX) return -EINVAL;
	portENTER_CRITICAL(&mux);
	for (unsigned int i = 0; i < OPS && ret != 0; i++) {
		if (used[i]) continue;
		ops[i] = *op;
		used[i] = true;
		ret = 0;
	}
	portEXIT_CRITICAL(&mux);
	if (ret == 0) {
		xTaskNotifyGive(radio_task);
		xTaskNotifyGive(radio_reader); /* builds a packet ahead */
	}
	return ret;
}

static uint64_t start_of(uint64_t t) { return t != 0U ? t : radio_ticks(radio_now_cycles()) + US(4000); }

static int op_tx(struct onrp_phy *p, const struct onrp_phy_tx *tx)
{
	struct onrp_phy_plcf h;
	struct radio_op op = {.type = RADIO_TX, .handle = tx->handle, .channel = tx->carrier != 0U ? tx->carrier : carrier, .network_id = network};
	int ret = onrp_phy_tx_plcf(tx, network, short_id, &h);

	(void)p;
	if (ret != 0) return ret;
	if (nr_octets(h.mcs, h.subslots) == 0U || tx->len > nr_octets(h.mcs, h.subslots) || tx->len > RADIO_DATA_MAX) return -EMSGSIZE;
	ret = onrp_phy_plcf_pack(&h, op.tx.header);
	if (ret < 0) return ret;
	op.tx.header_len = (uint8_t)ret;
	op.tx.mcs = h.mcs;
	op.tx.subslots = h.subslots;
	op.tx.lbt = tx->lbt_period != 0U;
	op.tx.lbt_dbm = tx->lbt_threshold_dbm;
	op.tx.len = tx->len;
	memcpy(op.tx.data, tx->data, tx->len);
	op.start = start_of(tx->start_time);
	op.end = op.start + (uint64_t)h.subslots * ONRP_PHY_SUBSLOT_TICKS;
	return add(&op);
}

static int op_rx(struct onrp_phy *p, const struct onrp_phy_rx *rx)
{
	struct radio_op op = {.type = RADIO_RX, .handle = rx->handle, .channel = rx->carrier != 0U ? rx->carrier : carrier, .network_id = network, .rx = *rx};

	(void)p;
	if (rx->duration == 0U) return -EINVAL;
	op.start = start_of(rx->start_time);
	op.end = op.start + rx->duration;
	return add(&op);
}

static int op_rssi(struct onrp_phy *p, const struct onrp_phy_rssi *r)
{
	struct radio_op op = {.type = RADIO_RSSI, .handle = r->handle, .channel = r->carrier != 0U ? r->carrier : carrier, .network_id = network, .rssi = *r};

	(void)p;
	if (r->subslots == 0U) return -EINVAL;
	op.start = start_of(r->start_time);
	op.end = op.start + (uint64_t)r->subslots * ONRP_PHY_SUBSLOT_TICKS;
	return add(&op);
}

static int op_cancel(struct onrp_phy *p, uint32_t handle)
{
	uint32_t gone[OPS];
	unsigned int n = 0;

	(void)p;
	portENTER_CRITICAL(&mux);
	for (unsigned int i = 0; i < OPS; i++) {
		if (!used[i] || (handle != ONRP_PHY_HANDLE_ALL && ops[i].handle != handle)) continue;
		used[i] = false;
		gone[n++] = ops[i].handle;
	}
	if (taken.on && (handle == ONRP_PHY_HANDLE_ALL || taken.op.handle == handle)) taken.cancel = true;
	portEXIT_CRITICAL(&mux);
	for (unsigned int i = 0; i < n; i++) done(gone[i], ONRP_PHY_ERR_CANCELED);
	return 0;
}

static void event_task(void *arg)
{
	static EXT_RAM_BSS_ATTR struct onrp_phy_evt e;

	(void)arg;
	for (;;) {
		if (xQueueReceive(events, &e, portMAX_DELAY) == pdTRUE) onrp_phy_deliver(&phy, &e);
	}
}

static int op_init(struct onrp_phy *p, const struct onrp_phy_cfg *cfg, onrp_phy_evt_cb_t cb, void *user)
{
	static StaticQueue_t queue;
	void *memory;

	if (events != NULL) return -EALREADY;
	memory = heap_caps_malloc(EVENTS * sizeof(struct onrp_phy_evt), MALLOC_CAP_SPIRAM);
	if (memory == NULL) return -ENOMEM;
	events = xQueueCreateStatic(EVENTS, sizeof(struct onrp_phy_evt), memory, &queue);
	p->cb = cb;
	p->user = user;
	network = cfg->network_id;
	carrier = cfg->carrier;
	profile = cfg->profile;
	/* The MAC runs in this task. */
	return xTaskCreatePinnedToCoreWithCaps(event_task, "phy", 10240, NULL, 14, NULL, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) == pdPASS ? 0 : -ENOMEM;
}

static int op_time(struct onrp_phy *p, uint64_t *now) { (void)p; *now = radio_ticks(radio_now_cycles()); return 0; }
static int op_power_set(struct onrp_phy *p, enum onrp_phy_power v) { (void)p; return v == ONRP_PHY_POWER_ON ? 0 : -ENOTSUP; }
static enum onrp_phy_power op_power(const struct onrp_phy *p) { (void)p; return ONRP_PHY_POWER_ON; }
static int op_profile_set(struct onrp_phy *p, enum onrp_phy_profile v) { (void)p; profile = v; return 0; }
static enum onrp_phy_profile op_profile(const struct onrp_phy *p) { (void)p; return profile; }
static uint16_t op_short_id(const struct onrp_phy *p) { (void)p; return short_id; }
static int op_short_id_set(struct onrp_phy *p, uint16_t v) { (void)p; short_id = v; return 0; }
static uint32_t op_network(const struct onrp_phy *p) { (void)p; return network; }
static int op_network_set(struct onrp_phy *p, uint32_t v) { (void)p; network = v; return 0; }
static uint16_t op_carrier(const struct onrp_phy *p) { (void)p; return carrier; }
static int op_carrier_set(struct onrp_phy *p, uint16_t v) { (void)p; carrier = v; return 0; }
static const struct onrp_phy_caps *op_caps(const struct onrp_phy *p) { (void)p; return &caps; }
static int op_responder(struct onrp_phy *p, onrp_phy_harq_responder_t fn, void *user)
{
	(void)p;
	portENTER_CRITICAL(&mux);
	responder.fn = fn;
	responder.user = user;
	portEXIT_CRITICAL(&mux);
	return 0;
}
static int op_harq_timing(struct onrp_phy *p, uint64_t grid, uint8_t delay)
{
	(void)p;
	portENTER_CRITICAL(&mux);
	responder.grid = grid;
	responder.grid_set = true;
	portEXIT_CRITICAL(&mux);
	return delay == ONRP_PHY_HARQ_DELAY_MAX ? 0 : -EINVAL; /* the only one there is time for */
}
static uint8_t op_harq_delay(const struct onrp_phy *p) { (void)p; return ONRP_PHY_HARQ_DELAY_MAX; }
static uint32_t op_dropped(const struct onrp_phy *p) { (void)p; return radio_count.dropped; }

static const struct onrp_phy_ops table = {
	.init = op_init, .power_set = op_power_set, .power = op_power, .profile_set = op_profile_set, .profile = op_profile,
	.time_get = op_time, .tx = op_tx, .rx = op_rx, .rssi = op_rssi, .cancel = op_cancel, .short_id = op_short_id,
	.short_id_set = op_short_id_set, .network_id = op_network, .network_id_set = op_network_set, .carrier = op_carrier,
	.carrier_set = op_carrier_set, .caps = op_caps, .harq_responder_set = op_responder, .harq_timing_set = op_harq_timing,
	.harq_delay = op_harq_delay, .dropped_events = op_dropped,
};

static struct onrp_phy phy = {.ops = &table};

struct onrp_phy *onrp_phy_nrf91(void) { return &phy; }
