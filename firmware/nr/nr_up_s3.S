/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* The transmit side's last step with the ESP32-S3's vector instructions. What it does: nr_kernels.h;
 * lane by lane: nr_kernels_c.c. */

	.section .iram1.nr_s3, "ax"

	/* A value is not used right after its load, which would wait: the taps take turns in q4 and q5,
	 * and the next sum starts while the last one is packed. */

	/* The sum in QACC: rounded, packed, stored; the next one's start. */
	.macro	finish
	ee.srcmb.s16.qacc	q4, a6, 0
	ee.ldqa.s16.128.ip	a3, 0
	ee.vsr.32	q5, q4
	ee.andq	q4, q4, q6
	ee.andq	q5, q5, q7
	ee.orq	q5, q4, q5
	ee.vld.128.ip	q4, a8, 16
	ee.vst.128.ip	q5, a4, 16
	ee.vld.128.ip	q5, a8, 16
	.endm

	.macro	four x0, x1, x2, x3
	ee.vmulas.s16.qacc.ld.ip	q4, a8, 16, \x0, q4
	ee.vmulas.s16.qacc.ld.ip	q5, a8, 16, \x1, q5
	ee.vmulas.s16.qacc	\x2, q4
	ee.vmulas.s16.qacc	\x3, q5
	finish
	.endm

	/* up(x a2, table a3, words a4, n a5) */
	.align	4
	.global	nr_s3_up
	.type	nr_s3_up, @function
nr_s3_up:
	entry	a1, 32
	beqz	a5, .Lup_end
	movi	a6, 6
	wsr.sar	a6
	movi	a6, 15
	addi	a8, a3, 16
	ee.vld.128.ip	q6, a8, 16
	ee.vld.128.ip	q7, a8, 16
	mov	a9, a8
	ee.ldqa.s16.128.ip	a3, 0
	ee.vld.128.ip	q4, a8, 16
	ee.vld.128.ip	q5, a8, 16
.Lup_round:
	mov	a10, a2
	addi	a2, a2, 8
	ee.vldbc.32.ip	q0, a10, 4
	ee.vldbc.32.ip	q1, a10, 4
	ee.vldbc.32.ip	q2, a10, 4
	ee.vldbc.32.ip	q3, a10, 4
	four	q0, q1, q2, q3
	four	q0, q1, q2, q3
	ee.vmulas.s16.qacc.ld.ip	q4, a8, 16, q0, q4
	ee.vldbc.32.ip	q0, a10, 0		/* the fifth, in the first one's place */
	ee.vmulas.s16.qacc.ld.ip	q5, a8, 16, q1, q5
	ee.vmulas.s16.qacc.ld.ip	q4, a8, 16, q2, q4
	ee.vmulas.s16.qacc	q3, q5
	ee.vmulas.s16.qacc	q0, q4
	finish
	four	q1, q2, q3, q0
	ee.vmulas.s16.qacc.ld.ip	q4, a8, 16, q1, q4
	ee.vmulas.s16.qacc.ld.ip	q5, a8, 16, q2, q5
	mov	a8, a9				/* the table again */
	ee.vmulas.s16.qacc	q3, q4
	ee.vmulas.s16.qacc	q0, q5
	finish
	addi	a5, a5, -1
	bnez	a5, .Lup_round
.Lup_end:
	retw
	.size	nr_s3_up, . - nr_s3_up
