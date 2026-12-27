/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/*
 * The transmit side's packet: samples for a header and a transport block (TS 103 636-3, as nr.h).
 * It shares working memory with nr_header() and nr_data(): one task for all of them.
 */
#ifndef NR_BUILD_H_
#define NR_BUILD_H_

#include "nr.h"

#define NR_BUILD_LEVEL 6000.0f /* effective value of the samples; peaks reach about 21000 */
#define NR_BUILD_MAX   (112U + 72U * (NR_SYMS_MAX - 2U)) /* samples of the longest packet */

struct nr_build {
	const uint8_t *header;
	uint8_t header_len;  /* 5: type 1, 10: type 2 */
	uint8_t mcs, subslots;
	uint8_t rv;          /* redundancy version, 0 to 3 */
	const uint8_t *data; /* filled up with zeros to nr_octets() */
	size_t len;
	uint32_t network_id; /* as for nr_data() */
};

/* Octets of a transport block; 0: not supported (more than one code block, too short). */
size_t nr_octets(unsigned int mcs, unsigned int subslots);

/* Samples in out (at a multiple of 16 octets, NR_BUILD_MAX), up to the guard interval; 0: not
 * supported, or data longer than nr_octets(). After nr_init(). */
size_t nr_build(const struct nr_build *b, struct nr_ci *out);

/* The header is in the samples NR_BUILD_HEADER to NR_BUILD_DATA - 1. This changes it in a packet that is built already;
 * between nr_header() and nr_data() of another packet, too. */
#define NR_BUILD_HEADER 112U
#define NR_BUILD_DATA   256U
void nr_build_header(const struct nr_build *b, struct nr_ci *out);

/* Time per part, when nr_clock is set: added up until cleared. */
enum nr_build_part { NR_B_CODE, NR_B_MATCH, NR_B_SYMBOLS, NR_B_COUNT };
extern uint32_t nr_build_times[NR_B_COUNT];

#endif
