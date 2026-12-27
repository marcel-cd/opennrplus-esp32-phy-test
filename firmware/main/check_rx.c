/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* check: the signal path's vector loops against the C ones, on random values, bit for bit. */
#include <string.h>

#include "check.h"
#include "link.h"
#include "nr_kernels.h"
#include "sdr_os.h"

#define ROUNDS  3000U
#define KERNELS 10U
#define IN      256U

static int16_t in[2][IN + 32U] __attribute__((aligned(16)));
static struct result {
	int16_t a[IN], b[IN], c[IN];
} out[2] __attribute__((aligned(16)));

static void run(const struct nr_kernels *k, unsigned int which, struct result *r, unsigned int any)
{
	static const uint8_t steps[8] = {4, 6, 4, 6, 4, 4, 6, 4};
	const struct nr_ci *x = (const struct nr_ci *)in[0], *y = (const struct nr_ci *)in[1];

	switch (which) {
	case 0:
		memcpy(r->c, in[1], 16);
		k->step1((const uint32_t *)in[0], r->a, r->b, 8U, r->c);
		break;
	case 1: k->step2(&in[0][any], &in[0][any + 128U], in[1], steps, (struct nr_ci *)r->a, 8U); break;
	case 2: k->corr(x, (int32_t (*)[3])r->a, 24U); break;
	case 3: k->dots(&in[0][any], any % 2U ? 4U : 64U, in[1], 4U, (int32_t (*)[2])r->a, 5U); break;
	case 4: k->turn(&x[any], y, (struct nr_ci *)r->a, 16U, 8U + any, any % 2U ? 16U : 0U); break;
	case 5:
		memcpy(r->b, in[0], sizeof(r->b));
		k->fft((struct nr_ci *)r->b, (struct nr_ci *)r->a, in[1]);
		break;
	case 6: k->equal(x, y, (struct nr_ci *)r->a, (struct nr_ci *)r->b, in[0][255] & 0x7fff); break;
	case 7: k->ring(x, y, (struct nr_ci *)r->a, in[0][255] & 0x7fff); break;
	case 8:
		memcpy(r->a, in[0], sizeof(r->a));
		k->flip(r->a, (const uint16_t *)in[1], IN / 16U);
		break;
	default: k->up(&x[any], in[1], (uint32_t *)r->a, 6U); break;
	}
}

int check_rx(void)
{
	static const char *const names[KERNELS] = {"step1", "step2", "corr", "dots", "turn", "fft", "equal", "ring", "flip", "up"};
	const struct nr_kernels *const set[2] = {&nr_kernels_c, &nr_kernels_s3};
	int ret = 0;

	for (unsigned int k = 0; k < KERNELS; k++) {
		uint32_t wrong = 0, cycles[2] = {0};

		for (unsigned int round = 0; round < ROUNDS; round++) {
			/* usual sizes, then the whole range: saturation has to agree too */
			const int32_t range = round % 2U == 0U ? 3000 : 0;

			check_fill(in[0], IN + 32U, range);
			check_fill(in[1], IN + 32U, range);
			if (k == 5U) { /* the table's first part is fixed */
				for (unsigned int i = 0; i < 16U; i++) in[1][i] = i >= 8U ? 16384 : i % 2U ? -32768 : 0;
			}
			memset(out, 0, sizeof(out));
			for (unsigned int s = 0; s < 2U; s++) {
				const uint32_t t = sdr_cycles32();

				run(set[s], k, &out[s], round / 2U % 8U);
				cycles[s] += sdr_cycles32() - t;
			}
			wrong += memcmp(&out[0], &out[1], sizeof(out[0])) != 0;
		}
		link_printf("%s: %lu of %u different, %lu cycles, in C %lu\n", names[k], (unsigned long)wrong, ROUNDS,
			    (unsigned long)(cycles[1] / ROUNDS), (unsigned long)(cycles[0] / ROUNDS));
		if (wrong != 0U) ret = -EIO;
	}
	return ret;
}
