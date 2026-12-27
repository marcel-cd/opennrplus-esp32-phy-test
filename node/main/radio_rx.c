/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Reception: radio.h. The radio's task filters the words into nr_stream's ring until the operation ends; the
 * reader on core 0 takes the packets out and makes events of them. */
#include <math.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>

#include "radio.h"
#include "stream.h"

#define OPEN_EARLY (300LL * RADIO_CYCLES_US) /* when there is time; the first sample comes some 30 us after the call */
#define GUARD      32U /* samples of guard interval at a packet's end */
#define SYNC_TAIL  (180LL * RADIO_CYCLES_US) /* after the end: a start before it is found by then */
#define TAIL_MAX   (2500LL * RADIO_CYCLES_US)

static struct nr_ci *memory;
static struct radio_op now;        /* the reader's own */
static const struct radio_op *op;  /* &now, or NULL: the reader has nothing to do */
static volatile enum onrp_phy_result result;
static int64_t end;         /* of the operation, cycles */
static int64_t base;        /* the cycle of sample 0 */
static volatile bool open, enough;
static bool first, expects;     /* the first sample; a child's packet, whose answer is prepared */
static volatile uint32_t stop;     /* reception ends at this cycle: a packet's end, an answer follows */
static struct radio_answer answer;
static int64_t packet_end;
static portMUX_TYPE base_mux = portMUX_INITIALIZER_UNLOCKED;

struct nr_ci *radio_memory(void) { return memory; }

/* At gain 25: from the noise the receiver shows without a signal (about -104 dBm in a channel); good to a few dB. */
int radio_dbm(float level)
{
	const int dbm = (int)lroundf(20.0f * log10f(NR_MAX(level, 1.0f))) - 104 - (radio_gain - 25);

	return NR_MIN(NR_MAX(dbm, -139), -1);
}

/* From the part of the synchronisation field's power that is the signal's. */
static int snr_quarters(float sync)
{
	const float s = NR_MIN(NR_MAX(sync, 0.05f), 0.999f);

	return (int)lroundf(40.0f * log10f(s / (1.0f - s)));
}

static void begin(uint32_t cycle)
{
	const int64_t t = (int64_t)sdr_cycles64(), at = t - (int32_t)(sdr_cycles32() - cycle);

	if (first) radio_count.open_late_us = MAX(radio_count.open_late_us, (int32_t)((at - radio_cycles(now.start)) / RADIO_CYCLES_US));
	first = false;
	nr_stream_break();
	portENTER_CRITICAL(&base_mux);
	base = at - (int64_t)nr_stream_made() * 10000 / 72;
	portEXIT_CRITICAL(&base_mux);
}

static void words(const uint32_t *w, uint32_t count)
{
	nr_stream_put(w, count);
	xTaskNotifyGive(radio_reader);
}

static bool more(void)
{
	const int64_t t = (int64_t)sdr_cycles64();

	if (enough || phy_canceled()) return false;
	if (t >= end + SYNC_TAIL && (!nr_stream_inside() || t >= end + TAIL_MAX)) return false;
	/* The next operation goes before a window that is still open. */
	return phy_next_needs() - t > 130LL * RADIO_CYCLES_US || nr_stream_inside();
}

/* Senders treated as out of range: on a bench everything hears everything, and a node there would never have a
 * router as its parent. Short RD IDs, 0: none. */
volatile uint16_t radio_ignored[RADIO_IGNORED], radio_only;

static bool ignored(uint16_t sender)
{
	if (radio_only != 0U && sender != radio_only) return true;
	for (size_t i = 0; i < RADIO_IGNORED; i++) {
		if (radio_ignored[i] != 0U && radio_ignored[i] == sender) return true;
	}
	return false;
}

static int64_t cycle_of(uint32_t sample)
{
	portENTER_CRITICAL(&base_mux);
	const int64_t t = base + (int64_t)sample * 10000 / 72;

	portEXIT_CRITICAL(&base_mux);
	return t;
}

/* False: for others. */
static bool mine(const struct nr_packet *p, struct onrp_phy_plcf *h)
{
	const uint16_t me = op->rx.receiver_filter;

	if (onrp_phy_plcf_unpack(p->header_len == 5U ? ONRP_PHY_PLCF_TYPE_1 : ONRP_PHY_PLCF_TYPE_2, p->header, h) != 0) return false;
	return !ignored(h->transmitter_id) && (op->rx.any_network || h->short_network_id == (op->network_id & 0xffU)) &&
	       (me == 0U || h->receiver_id == ONRP_PHY_SHORT_ID_BROADCAST || h->receiver_id == me) &&
	       !(op->rx.mode == ONRP_PHY_RX_CONTINUOUS && p->header_len == 10U && h->format == ONRP_PHY_FMT_HARQ);
}

/* One packet: an event, or nothing when it is for others. */
static void packet(const struct nr_packet *p, const uint8_t *data, int len, uint32_t at)
{
	static EXT_RAM_BSS_ATTR struct onrp_phy_evt e;
	struct onrp_phy_rx_info *const r = &e.rx;

	memset(&e, 0, offsetof(struct onrp_phy_evt, rx) + offsetof(struct onrp_phy_rx_info, data));
	if (!mine(p, &r->plcf)) {
		radio_count.others++;
		return;
	}
	const bool unicast = r->plcf.receiver_id != ONRP_PHY_SHORT_ID_BROADCAST;

	e.type = len > 0 ? ONRP_PHY_EVT_RX : ONRP_PHY_EVT_RX_ERR;
	e.rx_err = len > 0 ? 0 : ONRP_PHY_RX_ERR_PAYLOAD;
	e.handle = op->handle;
	r->stf_time = radio_ticks(cycle_of(at));
	r->rssi_2 = (int16_t)(2 * radio_dbm(p->level));
	r->snr = (int16_t)snr_quarters(p->sync);
	if (len > 0) {
		r->len = (uint16_t)len;
		memcpy(r->data, data, (size_t)len);
		radio_count.packets++;
		if (op->rx.mode == ONRP_PHY_RX_SINGLE_SHOT || (op->rx.mode == ONRP_PHY_RX_SEMICONTINUOUS && unicast && op->rx.receiver_filter != 0U)) enough = true;
	} else {
		radio_count.bad++;
	}
	phy_event(&e);
}

/* The header of a packet that is still arriving. */
static void arriving(const struct nr_packet *p, uint32_t at)
{
	const int64_t begins = cycle_of(at);
	struct onrp_phy_harq_req req = {.handle = op->handle, .stf_time = radio_ticks(begins), .rssi_2 = (int16_t)(2 * radio_dbm(p->level)), .snr = (int16_t)snr_quarters(p->sync)};
	uint64_t start;

	if (!expects || op->rx.mode == ONRP_PHY_RX_CONTINUOUS || !mine(p, &req.plcf)) return;
	answer.packet = radio_answer_ask(&req, &answer.handle, &start);
	if (answer.packet == NULL) return;
	answer.start = radio_cycles(start);
	answer.decoded = 0;
	answer.banks = 0;
	answer.filled = false;
	packet_end = cycle_of(at + 360U * p->subslots);
	/* + 12: what the decoder reads on, and the filter's length */
	stop = (uint32_t)cycle_of(at + 360U * p->subslots - GUARD + 12U) | 1U;
}

/* What the answer waits for. */
static void decoded(const struct nr_packet *p, bool right)
{
	const int32_t after = (int32_t)((radio_now_cycles() - packet_end) / RADIO_CYCLES_US);

	radio_count.decoded_us = MAX(radio_count.decoded_us, after);
	answer.decoded = right ? 1 : -1;
	radio_heard_decoded(p, after);
	if (!right) return;
	while (answer.banks == 0) {
	}
	for (unsigned int b = 1; b < 3U && answer.banks > 0; b++) radio_fill(answer.packet, b);
	answer.filled = true;
}

static void read_task(void *arg)
{
	static uint8_t data[256];
	uint32_t seen = 0;
	bool any = false;

	(void)arg;
	for (;;) {
		(void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		while (__atomic_load_n(&op, __ATOMIC_ACQUIRE) == NULL && radio_build_step()) {
		}
		if (__atomic_load_n(&op, __ATOMIC_ACQUIRE) == NULL) continue;
		const bool last = !open; /* read first: all words are in then */
		enum nr_stream_step s;

		do {
			struct nr_packet p;
			uint32_t at;
			int len;

			s = nr_stream_next(op->network_id, &p, data, &len, &at);
			if (s == NR_STREAM_START) {
				radio_count.unread++;
				radio_count.unread_dbm = radio_dbm(p.level);
				radio_heard(&p, INT32_MIN, radio_ticks(cycle_of(at)));
			}
			if (s == NR_STREAM_PACKET && !enough) {
				radio_count.loudest_dbm = MAX(radio_count.loudest_dbm, radio_dbm(p.level));
				if (stop != 0U && answer.decoded == 0) decoded(&p, len > 0);
				radio_heard(&p, len, radio_ticks(cycle_of(at)));
				packet(&p, data, len, at);
			} else if (s == NR_STREAM_WAIT && stop == 0U && !last && nr_stream_arriving(&p, &at) && !(any && at == seen)) {
				seen = at;
				any = true;
				arriving(&p, at);
				s = NR_STREAM_AGAIN;
			}
		} while (s != NR_STREAM_WAIT && !enough);
		if (last) {
			const uint32_t handle = op->handle;

			any = false;
			if (stop != 0U && answer.decoded == 0) answer.decoded = -1;
			__atomic_store_n(&op, NULL, __ATOMIC_RELEASE);
			phy_done(handle, result);
			xTaskNotifyGive(radio_reader); /* the packets to build */
		} else if (!expects && !nr_stream_inside()) {
			(void)radio_build_step();
		}
	}
}

void radio_rx_idle(void)
{
	while (__atomic_load_n(&op, __ATOMIC_ACQUIRE) != NULL) {
	}
}

int radio_rx(const struct radio_op *o)
{
	static const struct stream_user user = {begin, words, more, &stop};
	const int64_t start = radio_cycles(o->start) - OPEN_EARLY;
	struct onrp_phy_tx tx;
	struct stream_stats stats;
	uint32_t key;

	radio_rx_idle();
	end = radio_cycles(o->end);
	radio_count.rx++;
	if (end < (int64_t)sdr_cycles64()) {
		radio_count.late++;
		return ONRP_PHY_ERR_LATE;
	}
	if (radio_channel(o->channel) != 0) {
		radio_count.failed++;
		return ONRP_PHY_ERR_RADIO;
	}
	nr_stream_init(memory);
	now = *o;
	stop = 0;
	expects = radio_answer_expected(o->start, o->end, &tx, &key);
	const int64_t early = start - (int64_t)sdr_cycles64();

	if (early > 0) sdr_busy_wait_us((uint32_t)(early / RADIO_CYCLES_US));
	enough = false;
	first = true;
	open = true;
	__atomic_store_n(&op, &now, __ATOMIC_RELEASE); /* the last: the reader looks at it first */
	const int ret = stream_run(&user, &stats);
	const bool answers = stop != 0U, whole = answers && ret == 0 && (int32_t)(sdr_cycles32() - stop) >= 0;

	radio_count.breaks += stats.breaks;
	if (ret != 0) radio_count.failed++;
	result = ret != 0 ? ONRP_PHY_ERR_RADIO : phy_canceled() ? ONRP_PHY_ERR_CANCELED : ONRP_PHY_OK;
	if (answers && !whole) answer.banks = -1;
	__atomic_store_n(&open, false, __ATOMIC_RELEASE);
	xTaskNotifyGive(radio_reader);
	if (!answers) {
		/* The reader may have asked for one just now, too late to be sent. */
		if (!expects) return RADIO_LATER;
		answer.banks = -1;
		radio_rx_idle();
		if (stop == 0U) return RADIO_LATER;
	}
	enum onrp_phy_result sent = whole ? radio_tx_answer(&answer, o->channel) : ONRP_PHY_ERR_NOT_SENT;

	radio_rx_idle(); /* the reader has done with the packet's words */
	radio_packet_give(answer.packet);
	phy_done(answer.handle, sent);
	return RADIO_LATER;
}

/* The fast memory is in four pieces of 22 to 47 kB, and the decoder needs most of it: so the largest blocks are
 * taken first, whatever the order in which they are asked for. */
static struct { size_t size; void *at; } blocks[] = {
	{8U * (NR_K_MAX + 1U) * sizeof(int16_t), NULL}, /* the turbo decoder's */
	{NR_STREAM_MEMORY * sizeof(struct nr_ci), NULL},
	{3U * (NR_K_MAX + 4U) * sizeof(int16_t), NULL}, /* its input */
	{(NR_SYMS_MAX - 1U) * 56U * sizeof(struct nr_ci), NULL}, /* the received symbols, 56 subcarriers each */
	{4608U, NULL},                                  /* the reader's stack */
};

void *radio_fast(size_t n)
{
	void *p = heap_caps_aligned_alloc(16, n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);

	return p != NULL ? p : heap_caps_aligned_alloc(16, n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

static void *fast(size_t n) { return heap_caps_aligned_alloc(16, n, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA); }

static void *internal(size_t n)
{
	for (size_t i = 0; i < sizeof(blocks) / sizeof(blocks[0]); i++) {
		if (blocks[i].size != n || blocks[i].at == NULL) continue;
		void *at = blocks[i].at;

		blocks[i].at = NULL;
		return at;
	}
	return fast(n);
}

int radio_rx_init(void)
{
	static StaticTask_t reader_tcb;

	for (size_t i = 0; i < sizeof(blocks) / sizeof(blocks[0]); i++) blocks[i].at = fast(blocks[i].size);
	memory = internal(NR_STREAM_MEMORY * sizeof(*memory));
	StackType_t *const stack = internal(4608U);

	if (memory == NULL || stack == NULL || nr_init(internal) != 0 || radio_build_init() != 0) {
		heap_caps_print_heap_info(MALLOC_CAP_INTERNAL);
		return -ENOMEM;
	}
	radio_reader = xTaskCreateStaticPinnedToCore(read_task, "reader", 4608U, NULL, 18, stack, &reader_tcb, 0);
	/* Once for nothing: code and tables into the cache. */
	nr_stream_init(memory);
	nr_stream_put((const uint32_t *)(const void *)&memory[NR_STREAM_RING], STREAM_UNIT);
	nr_stream_init(memory);
	return 0;
}
