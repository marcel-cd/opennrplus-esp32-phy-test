/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* OpenNR+'s radio interface (<onrp/phy.h>) on the ESP32-S3: its files among themselves.
 *   phy.c          the interface: takes operations, delivers events
 *   radio.c        the radio's task (core 1): one operation after another at its time
 *   radio_rx.c     reception: the words on core 1, the reader with the decoder on core 0
 *   radio_build.c  the reader's other work: packets to send, built ahead
 *   radio_answer.c a router's answer to a child, soon after the child's packet
 *   radio_tx.c     sending
 *   radio_heard.c  the last packets, for the console
 *   radio_rssi.c   a channel's level, subslot by subslot */
#ifndef RADIO_H_
#define RADIO_H_

#include <stdbool.h>
#include <stdint.h>

#include <onrp/phy.h>

#include "nr_build.h"
#include "nr_stream.h"
#include "nr_up.h"
#include "sdr_os.h"

#define RADIO_CHANNEL_MIN 1657U /* band 1 */
#define RADIO_CHANNEL_MAX 1677U
#define RADIO_POWER_STEP  7     /* of the radio's 0 to 17; no code here goes higher */
#define RADIO_DATA_MAX    256U
#define RADIO_CYCLES_US   240
#define RADIO_OPS         16U

/* What the MAC plans with, in us: from now to a start; from one operation's end to the next one's start. The
 * simulator's limits for a router: 2000 for sending, and receiving no more than the gap. */
#define RADIO_LEAD_TX_US 2000U
#define RADIO_LEAD_RX_US 350U
#define RADIO_GAP_US     390U

struct radio_op {
	enum { RADIO_TX, RADIO_RX, RADIO_RSSI } type;
	uint32_t handle;
	uint64_t start, end; /* stack ticks */
	uint16_t channel;
	uint32_t network_id;
	union {
		struct onrp_phy_rx rx;
		struct {
			uint8_t header[ONRP_PHY_PLCF_MAX_LEN], header_len, mcs, subslots;
			uint16_t len;
			bool lbt;
			int8_t lbt_dbm;
			uint8_t data[RADIO_DATA_MAX];
		} tx;
		struct onrp_phy_rssi rssi;
	};
};

/* An operation without its content. */
struct radio_head {
	int type;
	uint32_t handle;
	uint64_t start, end;
};

/* A packet built ahead: all but the radio's words, which are made in the banks (radio_build.c). */
struct radio_packet {
	enum { PACKET_FREE, PACKET_SAMPLES, PACKET_READY } state;
	bool playing;        /* in use: stays */
	bool answer;
	uint32_t key;        /* the operation's handle; an answer: the MAC's number for it */
	uint64_t start;
	struct onrp_phy_tx tx; /* an answer: what the MAC had prepared, with data */
	struct nr_build b;
	uint8_t header[ONRP_PHY_PLCF_MAX_LEN], data[RADIO_DATA_MAX];
	size_t samples;
	struct nr_up_plan plan;
	struct nr_ci *x;      /* an answer's first samples, for another header */
	struct nr_ci *middle; /* all of it at 4 MS/s */
};

struct radio_count {
	uint32_t rx, tx, late, busy, failed;   /* operations */
	uint32_t packets, bad, others, breaks; /* packets for us, with wrong data, for others; breaks in the reception */
	uint32_t dropped;                      /* events */
	uint32_t why, busy_rssi;               /* the last break in a measurement (stream.h); of 1000, its core's load */
	uint32_t unread;                       /* starts without a readable header */
	int32_t unread_dbm, loudest_dbm;       /* the last one's level; the loudest packet's */
	int32_t open_late_us;                  /* the largest delay of a receiver's first sample */
	uint32_t built, build_us;              /* packets built ahead, the longest time for one of the two steps */
	uint32_t asked, answered;              /* packets that want an answer; answers sent */
	uint32_t not_built, wrong, too_late;   /* answers not sent: another one was prepared, wrong data, not in time */
	uint32_t other_header;                 /* answers whose header was not the one built ahead */
	int32_t decoded_us, spare_us;          /* after the packet's end: the latest decoded; before the answer: the least left */
};
extern struct radio_count radio_count;

/* Brings the radio up and starts its tasks. 0 or a negative errno. */
int radio_start(void);
extern TaskHandle_t radio_task, radio_reader;

/* The stack's time: this chip's cycles, by the network's clock. Cycles are those of core 1. */
uint64_t radio_ticks(int64_t cycles);
int64_t radio_cycles(uint64_t ticks);
int64_t radio_now_cycles(void); /* on any core */

/* phy.c, for the radio's task: the earliest operation (false: none), without and with taking it. */
bool phy_next(struct radio_op *op, bool take);
/* When a reception has to end for the earliest one, in cycles; INT64_MAX: none. */
int64_t phy_next_needs(void);
bool phy_canceled(void); /* the one taken */
void phy_done(uint32_t handle, enum onrp_phy_result result);
void phy_event(struct onrp_phy_evt *e); /* copied; its time is set here */
/* The operations with the radio, the one taken too. */
unsigned int phy_heads(struct radio_head *h, unsigned int most);
bool phy_op(uint32_t handle, struct radio_op *op); /* one that is not taken yet */
uint16_t phy_next_channel(void);                   /* the earliest one's; 0: none waits */
uint32_t phy_network(void);
uint16_t phy_short_id(void);
/* The MAC's responder and when it answers (<onrp/phy/harq.h>). */
struct phy_responder {
	onrp_phy_harq_responder_t fn;
	void *user;
	bool grid_set;
	uint64_t grid;
};
struct phy_responder phy_responder(void);
struct onrp_phy *phy_self(void);

/* radio_rx.c */
#define RADIO_LATER 0xff /* the reader ends the operation */
int radio_rx_init(void);
int radio_rx(const struct radio_op *op);
void radio_rx_idle(void);         /* waits until the reader has done with the last reception */
struct nr_ci *radio_memory(void); /* NR_STREAM_MEMORY samples, free while nothing is received */
int radio_dbm(float level);       /* the level nr_find() gives, about */
void *radio_fast(size_t octets);  /* internal memory if there is some, else external */

/* radio_build.c, the reader's: one step of the most urgent packet; false: nothing to do. */
int radio_build_init(void);
bool radio_build_step(void);
/* Any core: the operation's packet, once it is ready, else NULL; it stays until given back. */
struct radio_packet *radio_packet_take(uint32_t handle);
void radio_packet_give(struct radio_packet *p);
/* The one the MAC wants now, by its content; NULL: not there. */
struct radio_packet *radio_packet_like(const struct onrp_phy_tx *tx);
void radio_fill(const struct radio_packet *p, unsigned int bank);

/* radio_answer.c, the reader's. */
struct onrp_node;
void radio_answers_of(const struct onrp_node *node); /* where the MAC keeps its prepared answers */
/* The answer prepared for a child's packet expected from start to end; false: none. key: changes with the answer. */
bool radio_answer_expected(uint64_t start, uint64_t end, struct onrp_phy_tx *tx, uint32_t *key);
/* A header for us is read: asks the MAC, puts the answer's header in. NULL: none. */
struct radio_packet *radio_answer_ask(const struct onrp_phy_harq_req *req, uint32_t *handle, uint64_t *start);

/* radio_tx.c */
enum onrp_phy_result radio_tx(const struct radio_op *op);
/* An answer, right after the packet's last word: the reader says what became of the packet, and fills banks 1 and 2. */
struct radio_answer {
	struct radio_packet *packet;
	uint32_t handle;
	int64_t start;        /* cycles */
	volatile int decoded; /* 1 right, -1 wrong */
	volatile int banks;   /* 1: the reader may fill, -1: must not */
	volatile bool filled;
};
enum onrp_phy_result radio_tx_answer(struct radio_answer *a, uint16_t channel);

/* radio_rssi.c */
enum onrp_phy_result radio_rssi(const struct radio_op *op);

/* radio.c: to the receiver's frequency for a channel. */
int radio_channel(uint16_t channel);
void radio_channel_is(uint16_t channel); /* the transmitter left it there */
/* The channel's kHz for the driver, its MHz returned: before the transmitter goes there. */
uint32_t radio_channel_mhz(uint16_t channel);
extern bool radio_on_receive; /* no need to tune before receiving */
void radio_trace(void); /* prints the last operations */
/* radio_heard.c: the last starts of packets, for the command `heard`. len: octets, 0 or less: wrong, INT32_MIN: no header. */
void radio_heard(const struct nr_packet *p, int32_t len, uint64_t at);
void radio_heard_decoded(const struct nr_packet *p, int32_t after_us); /* a packet that wants an answer; 0 half iterations: wrong */
void radio_heard_print(void);
#define RADIO_IGNORED 8U
extern volatile uint16_t radio_ignored[RADIO_IGNORED]; /* Short RD IDs of senders not heard; 0: none */
extern volatile uint16_t radio_only;                   /* the only sender heard; 0: all */
/* radio_rssi.c: of the last frame, by subslot (to 128 us), all 16 MHz: effective value and peak, of 512. */
extern struct radio_raw {
	uint16_t level[48], peak[48];
} radio_raw;

extern volatile int radio_gain;  /* asked for; the task sets it */

#endif
