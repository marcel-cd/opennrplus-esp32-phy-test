/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* listen: capture, decode on the chip, print every packet and the time of every step. */
#ifndef LISTEN_H_
#define LISTEN_H_

#include <stdint.h>

#include "nr_stream.h"

/* 0, or a negative errno. */
int listen_run(uint32_t channel, uint32_t seconds, uint32_t network_id);

/* Without gaps, on both cores (hear.c). */
int hear_run(uint32_t channel, uint32_t seconds, uint32_t network_id);

/* A router's beacons, each one's time predicted (follow.c). Times are in cycles of 1/240 us. -ETIMEDOUT: no beacon. */
int follow_run(uint32_t channel, uint32_t seconds, uint32_t network_id);

/* The decoder ready, and NR_STREAM_MEMORY samples; NULL: no memory. */
struct nr_ci *listen_memory(void);
/* To a channel, for nr_front; and the driver's setting back. */
int listen_tune(uint32_t channel);
void listen_untune(void);

/* Decodes recorded packets again and again; prints the time of every stage. */
int listen_bench(uint32_t network_id);

#endif
