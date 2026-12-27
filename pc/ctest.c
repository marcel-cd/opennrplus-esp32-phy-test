/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* The chip's decoder on the PC: 32 bit receive words on stdin, one line per packet. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nr.h"
#include "nr_build.h"
#include "nr_up.h"
#include "nr_stream.h"

static void *aligned(size_t n) { return aligned_alloc(16, (n + 15U) & ~(size_t)15U); }

static void show(const struct nr_packet *p, const uint8_t *out, int len)
{
	for (int i = 0; i < p->header_len; i++) printf("%02x", p->header[i]);
	printf(" ");
	if (len <= 0) printf("(%d)", len);
	for (int i = 0; i < len; i++) printf("%02x", out[i]);
	printf(" k=%u halves=%u\n", p->k, p->halves);
}

/* The same through nr_stream, in uneven pieces, as the banks come. */
static int stream(const uint32_t *w, size_t n, uint32_t id)
{
	struct nr_packet p;
	uint8_t out[256];
	uint32_t at;
	int len;

	nr_stream_init(aligned(NR_STREAM_MEMORY * sizeof(struct nr_ci)));
	for (size_t i = 0, part; i < n; i += part) {
		part = NR_MIN(2048U + (size_t)rand() % 9U - 4U, n - i);
		nr_stream_put(&w[i], part);
		for (enum nr_stream_step s; (s = nr_stream_next(id, &p, out, &len, &at)) != NR_STREAM_WAIT;) {
			if (s != NR_STREAM_PACKET) continue;
			printf("%u %.1f %.2f ", at, p.cfo / 6.2831853f * NR_FS / 1000.0f, p.sync);
			show(&p, out, len);
		}
	}
	fprintf(stderr, "sync %u header %u data %u lost %u\n", nr_stream_count.sync, nr_stream_count.header,
		nr_stream_count.data, nr_stream_count.lost);
	return 0;
}

/* build|up|air <mcs> <subslots> <rv> <header> <data>, both in hex: the samples to stdout, or the radio's words,
 * made in pieces of changing size;
 * air: from three banks, 0 in the holes between them. */
static int build(char **v, uint32_t id, const char *what)
{
	static struct nr_ci out[NR_BUILD_MAX] __attribute__((aligned(16)));
	static uint8_t octets[2][400];
	size_t len[2];

	for (int i = 0; i < 2; i++) {
		len[i] = strlen(v[3 + i]) / 2U;
		for (size_t j = 0; j < len[i]; j++) {
			const char two[3] = {v[3 + i][2U * j], v[3 + i][2U * j + 1U], 0};

			octets[i][j] = (uint8_t)strtoul(two, NULL, 16);
		}
	}
	const struct nr_build b = {.header = octets[0], .header_len = (uint8_t)len[0], .mcs = (uint8_t)atoi(v[0]),
				   .subslots = (uint8_t)atoi(v[1]), .rv = (uint8_t)atoi(v[2]), .data = octets[1],
				   .len = len[1], .network_id = id};

	const size_t n = nr_build(&b, out);

	if (!strcmp(what, "build")) {
		fwrite(out, sizeof(out[0]), n, stdout);
		return 0;
	}
	static uint32_t words[70000] __attribute__((aligned(16)));
	const size_t count = nr_up_words(n);

	if (!strcmp(what, "air")) {
		static uint32_t bank[3][16384] __attribute__((aligned(16)));
		uint32_t *const banks[3] = {bank[0], bank[1], bank[2]};
		const uint32_t hole[NR_UP_HOLE] = {0};
		size_t counts[3];

		if (nr_up_banks(out, n, banks, counts) != 0) return 0;
		/* The same in parts, the header last, as for a router's answer. */
		static struct nr_ci x[NR_BUILD_MAX] __attribute__((aligned(16))), middle[9000] __attribute__((aligned(16)));
		static uint32_t part[16384] __attribute__((aligned(16)));
		struct nr_build other = b;
		struct nr_up_plan plan;
		uint8_t none[10] = {0, octets[0][1]}; /* a type 1 header's second octet scrambles the data */

		other.header = none;
		(void)nr_build(&other, x);
		if (nr_up_middle(x, n, 0, 0, NULL) > 9000U) return 1;
		(void)nr_up_middle(x, n, 0, n, middle);
		if (nr_up_plan(x, n, &plan) != 0) return 1;
		nr_build_header(&b, x);
		(void)nr_up_middle(x, n, NR_BUILD_HEADER, NR_BUILD_DATA, middle);
		/* Another header may move a border between banks, so against the words made in one go. */
		nr_up_start(out, n);
		nr_up_next(words, plan.begin[2] + plan.made[2]);
		for (int i = 2; i >= 0; i--) {
			nr_up_from(middle, plan.begin[i], part, plan.made[i]);
			if (memcmp(part, &words[plan.begin[i]], plan.made[i] * 4U) != 0) fprintf(stderr, "bank %d differs in parts\n", i);
		}
		for (int i = 0; i < 3; i++) {
			if (i != 0) fwrite(hole, sizeof(hole), 1, stdout);
			fwrite(bank[i], sizeof(uint32_t), counts[i], stdout);
		}
		return 0;
	}

	nr_up_start(out, n);
	for (size_t at = 0, piece = 1; at < count; at += piece, piece = piece * 5U % 4999U) {
		piece = NR_MIN(piece * NR_UP_UNIT, count - at);
		nr_up_next(&words[at], piece);
		piece = NR_MAX(piece, 1U);
	}
	fwrite(words, sizeof(words[0]), count, stdout);
	return 0;
}

int main(int argc, char **argv)
{
	static uint32_t w[2000000] __attribute__((aligned(16)));
	static struct nr_ci x[6000] __attribute__((aligned(16)));
	const uint32_t id = argc > 1 ? (uint32_t)strtoul(argv[1], NULL, 0) : 0U;

	if (nr_init(aligned) != 0) return 1;
	if (argc == 8) return build(argv + 3, id, argv[2]);
	const size_t n = fread(w, 4, 2000000, stdin);
	if (argc > 2) return stream(w, n, id);
	nr_front_reset();
	/* in two uneven parts, as the chip's banks come */
	(void)nr_front(w, n / 3U + 1U, x, 6000);
	const size_t got = nr_front(w + n / 3U + 1U, n - n / 3U - 1U, x, 6000);
	struct nr_packet p = {0};

	for (size_t from = 0; nr_find(x, got, from, &p) == 0; from = p.start + 200U) {
		uint8_t out[256];

		printf("%zu %.1f %.2f ", p.start, p.cfo / 6.2831853f * NR_FS / 1000.0f, p.sync);
		if (nr_header(x, got, &p) != 0) {
			puts("- -");
			continue;
		}
		const int len = nr_data(x, got, &p, id, out);

		show(&p, out, len);
	}
	return 0;
}
