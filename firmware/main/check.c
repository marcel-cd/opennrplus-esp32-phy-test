/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* check: the turbo decoder's vector loops against the C ones, on random values, bit for bit. */
#include <string.h>

#include "check.h"
#include "link.h"
#include "nr_turbo_kernels.h"
#include "sdr_os.h"

#define K 24U
#define VEC __attribute__((aligned(16)))

struct buffers {
	int16_t beta[8U * (K + 1U)], a[K], b[K], c[K];
	uint8_t bits[K / 8U];
} VEC;

static int16_t x[K] VEC, z[K + 1U] VEC, start[8U * (K + 1U)] VEC;

void check_fill(int16_t *v, size_t n, int32_t range)
{
	static uint32_t r = 0x2545f491U; /* xorshift: the hardware's generator waits too long */

	for (size_t i = 0; i < n; i++) {
		r ^= r << 13;
		r ^= r >> 17;
		r ^= r << 5;
		v[i] = (int16_t)(r >> 8);
		if (range != 0) v[i] = (int16_t)(v[i] % range);
	}
}

int check_kernels(void)
{
	static struct buffers out[2] VEC;
	static const char *const names[5] = {"beta", "alpha", "llr", "add", "pack"};
	const struct nr_turbo_kernels *const set[2] = {&nr_turbo_c, &nr_turbo_s3};
	const int16_t *c = nr_turbo_const[0];
	uint32_t wrong[5] = {0};

	for (unsigned int round = 0; round < 20000U; round++) {
		/* usual sizes, then the whole range: saturation has to agree too */
		const int32_t range = round % 2U == 0U ? 1000 : 0;

		check_fill(x, K, range);
		check_fill(z, K + 1U, range);
		check_fill(start, 8U * (K + 1U), range * 8);
		for (unsigned int kernel = 0; kernel < 5U; kernel++) {
			memset(out, 0, sizeof(out));
			for (unsigned int s = 0; s < 2U; s++) {
				struct buffers *o = &out[s];

				memcpy(o->beta, start, sizeof(start));
				/* z is not at a multiple of 16 octets in the decoder either */
				if (kernel == 0U) set[s]->beta(&x[K - 1U], &z[K], &o->beta[8U * K], K, c);
				if (kernel == 1U) set[s]->alpha(x, &z[1], o->beta, K, c);
				if (kernel == 2U) set[s]->llr(start, x, o->a, o->b, K / 8U, c);
				if (kernel == 3U) set[s]->add(x, z, o->c, K / 8U, c);
				if (kernel == 4U) set[s]->pack(x, o->bits, K / 8U, c);
			}
			wrong[kernel] += memcmp(&out[0], &out[1], sizeof(out[0])) != 0;
		}
	}
	int ret = check_rx();

	for (unsigned int kernel = 0; kernel < 5U; kernel++) {
		link_printf("%s: %lu of 20000 different\n", names[kernel], (unsigned long)wrong[kernel]);
		if (wrong[kernel] != 0U) ret = -EIO;
	}
	return ret;
}
