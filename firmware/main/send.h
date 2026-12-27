/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Only in the image of `make build-send`. */
#ifndef SEND_H_
#define SEND_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SEND_NET 0x00DECE01U /* of OpenNR+'s dev.conf: `pp pong` hears only its own network */
#define SEND_ID  0x5A53U

/* mcs 1 (3 subslots) or 3 (4 subslots), power_step 0 (the radio's lowest) to 10, count 1 to 60, channels 1660 to 1662:
 * -EINVAL for anything else. -EBUSY: the channel is in use. */
bool send_allowed(uint32_t channel, uint32_t count, uint32_t mcs, uint32_t power_step);

/* Sends count test packets, one a second. Listens before each one. */
int send_run(uint32_t channel, uint32_t count, uint32_t mcs, uint32_t power_step);

/* The same, and listens for each one's answer, answer_us after the packet's start (start to start). settle_us: what the
 * oscillator gets after each change of frequency, 20 to 3000; 0: the driver's usual way (3 ms, and it searches). */
int ping_run(uint32_t channel, uint32_t count, uint32_t mcs, uint32_t power_step, uint32_t settle_us, uint32_t answer_us);

/* Only the listening before the first packet, about 5 s, on any channel. 0: quiet; -EBUSY: in use. */
int send_quiet(uint32_t channel);

struct send_result {
	uint64_t start;         /* the cycle at which the packet's first sample went out */
	uint32_t to_send_us;    /* from the receiver to the first word possible */
	uint32_t to_receive_us; /* from the last word to the receiver, ready */
	uint32_t noise, octets;
	size_t counts[3];       /* words in the banks */
};

/* The caller has checked it (send_allowed) and set the power. send_prepare: listens (first: 5 s for packets, too) and
 * puts the packet with this message into the banks; no reception between it and send_at. */
int send_prepare(uint32_t channel, bool first, uint32_t mcs, const uint8_t *message, size_t len, struct send_result *r);
/* start: the cycle of the packet's first sample; 0: as soon as possible. -ETIME: too late, nothing sent but the carrier. */
int send_at(uint32_t channel, int64_t start, struct send_result *r);

/* A ping, a second after the one before; number 0 listens for 5 s first. */
int send_ping(uint32_t channel, uint32_t number, uint32_t mcs, struct send_result *r);

/* The oscillator's settings for sending and receiving on a channel, found once and kept by the driver; sends nothing
 * (ping.c). settle_us as for ping_run. Afterwards esp_sdr_fastlock_reset(). */
int send_fast(uint32_t channel, uint32_t settle_us);

/* Packets in the slots that a Nordic board in `pp ft` expects (OpenNR+ firmware/stack/src/bench/pingpong_sync.h): halfway between
 * its beacons, `earlier_ns` before the time its beacons give. It answers with each one's timing error. The caller has
 * looked for packets of others on the channel. */
int uplink_run(uint32_t channel, uint32_t count, uint32_t mcs, uint32_t power_step, int32_t earlier_ns);

#endif
