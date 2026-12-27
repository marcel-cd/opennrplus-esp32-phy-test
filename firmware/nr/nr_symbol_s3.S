/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* From the symbols to soft bits, with the ESP32-S3's vector instructions (its technical reference
 * manual, chapter 1). What each does: nr_kernels.h; lane by lane: nr_kernels_c.c. */
#define TOP 400	/* NR_SOFT_TOP */

	.section .dram1.nr_s3, "aw"
	.align	16
bit_const:
	.short	1, 2, 4, 8, 16, 32, 64, 128
	.short	256, 512, 1024, 2048, 4096, 8192, 16384, -32768

	.section .iram1.nr_s3, "ax"

	/* turn(in a2, by a3, out a4, n a5, shift a6, by_step a7) */
	.align	4
	.global	nr_s3_turn
	.type	nr_s3_turn, @function
nr_s3_turn:
	entry	a1, 32
	wsr.sar	a6
	ee.ld.128.usar.ip	q0, a2, 16
	loopgtz	a5, .Lturn_end
	ee.vld.128.ip	q1, a2, 16
	ee.vld.128.xp	q3, a3, a7
	ee.src.q	q2, q0, q1
	ee.orq	q0, q1, q1
	ee.cmul.s16	q2, q2, q3, 0
	ee.cmul.s16	q2, q2, q3, 1
	ee.vst.128.ip	q2, a4, 16
.Lturn_end:
	retw
	.size	nr_s3_turn, . - nr_s3_turn

	/* fft(t a2, out a3, table a4): radix 4; a to d in q0 to q3, its results in q3 q1 q4 q0 */
	.align	4
	.global	nr_s3_fft
	.type	nr_s3_fft, @function
nr_s3_fft:
	entry	a1, 32
	movi	a8, 15
	wsr.sar	a8
	ee.vld.128.ip	q7, a4, 16
	ee.vld.128.ip	q6, a4, 16
	movi	a10, 4
	mov	a8, a2
	addi	a9, a4, 48
	loopgtz	a10, .Lfft1
	ee.vld.128.ip	q0, a8, 64
	ee.vld.128.ip	q1, a8, 64
	ee.vld.128.ip	q2, a8, 64
	ee.vld.128.ip	q3, a8, -192
	ee.vadds.s16	q4, q0, q2
	ee.vsubs.s16	q0, q0, q2
	ee.vadds.s16	q2, q1, q3
	ee.vsubs.s16	q1, q1, q3
	ee.vadds.s16	q3, q4, q2
	ee.vsubs.s16	q4, q4, q2
	ee.cmul.s16	q2, q1, q7, 0
	ee.cmul.s16	q2, q1, q7, 1
	ee.vadds.s16	q1, q0, q2
	ee.vsubs.s16	q0, q0, q2
	ee.vmul.s16	q3, q3, q6
	ee.vld.128.ip	q5, a9, 16
	ee.cmul.s16	q1, q1, q5, 0
	ee.cmul.s16	q1, q1, q5, 1
	ee.vld.128.ip	q5, a9, 16
	ee.cmul.s16	q4, q4, q5, 0
	ee.cmul.s16	q4, q4, q5, 1
	ee.vld.128.ip	q5, a9, 16
	ee.cmul.s16	q0, q0, q5, 0
	ee.cmul.s16	q0, q0, q5, 1
	ee.vst.128.ip	q3, a8, 64
	ee.vst.128.ip	q1, a8, 64
	ee.vst.128.ip	q4, a8, 64
	ee.vst.128.ip	q0, a8, -176
.Lfft1:
	mov	a8, a2
	mov	a9, a4
	loopgtz	a10, .Lfft2
	ee.vld.128.ip	q0, a8, 16
	ee.vld.128.ip	q1, a8, 16
	ee.vld.128.ip	q2, a8, 16
	ee.vld.128.ip	q3, a8, -48
	ee.vadds.s16	q4, q0, q2
	ee.vsubs.s16	q0, q0, q2
	ee.vadds.s16	q2, q1, q3
	ee.vsubs.s16	q1, q1, q3
	ee.vadds.s16	q3, q4, q2
	ee.vsubs.s16	q4, q4, q2
	ee.cmul.s16	q2, q1, q7, 0
	ee.cmul.s16	q2, q1, q7, 1
	ee.vadds.s16	q1, q0, q2
	ee.vsubs.s16	q0, q0, q2
	ee.vmul.s16	q3, q3, q6
	ee.vld.128.ip	q5, a9, 16
	ee.cmul.s16	q1, q1, q5, 0
	ee.cmul.s16	q1, q1, q5, 1
	ee.vld.128.ip	q5, a9, 16
	ee.cmul.s16	q4, q4, q5, 0
	ee.cmul.s16	q4, q4, q5, 1
	ee.vld.128.ip	q5, a9, -32
	ee.cmul.s16	q0, q0, q5, 0
	ee.cmul.s16	q0, q0, q5, 1
	ee.vst.128.ip	q3, a8, 16
	ee.vst.128.ip	q1, a8, 16
	ee.vst.128.ip	q4, a8, 16
	ee.vst.128.ip	q0, a8, 16
.Lfft2:
	loopgtz	a10, .Lfft3
	ee.vld.128.ip	q0, a2, 64
	ee.vld.128.ip	q1, a2, 64
	ee.vld.128.ip	q2, a2, 64
	ee.vld.128.ip	q3, a2, -176
	ee.vzip.32	q0, q2
	ee.vzip.32	q1, q3
	ee.vzip.32	q0, q1
	ee.vzip.32	q2, q3
	ee.vadds.s16	q4, q0, q2
	ee.vsubs.s16	q0, q0, q2
	ee.vadds.s16	q2, q1, q3
	ee.vsubs.s16	q1, q1, q3
	ee.vadds.s16	q3, q4, q2
	ee.vsubs.s16	q4, q4, q2
	ee.cmul.s16	q2, q1, q7, 0
	ee.cmul.s16	q2, q1, q7, 1
	ee.vadds.s16	q1, q0, q2
	ee.vsubs.s16	q0, q0, q2
	ee.vst.128.ip	q3, a3, 64
	ee.vst.128.ip	q1, a3, 64
	ee.vst.128.ip	q4, a3, 64
	ee.vst.128.ip	q0, a3, -176
.Lfft3:
	retw
	.size	nr_s3_fft, . - nr_s3_fft

	/* equal(y a2, ab a3, h a4, z a5, part a6) */
	.align	4
	.global	nr_s3_equal
	.type	nr_s3_equal, @function
nr_s3_equal:
	entry	a1, 48
	movi	a8, 15
	wsr.sar	a8
	movi	a8, TOP
	s16i	a8, a1, 0
	s16i	a6, a1, 2
	neg	a8, a8
	s16i	a8, a1, 4
	mov	a8, a1
	ee.vldbc.16.ip	q6, a8, 2
	ee.vldbc.16.ip	q7, a8, 2
	ee.vldbc.16.ip	q5, a8, 2
	movi	a8, 224
	add	a7, a3, a8
	movi	a8, 14
	loopgtz	a8, .Lequal_end
	ee.vld.128.ip	q0, a3, 16
	ee.vld.128.ip	q1, a7, 16
	ee.vld.128.ip	q2, a2, 16
	ee.vsubs.s16	q1, q1, q0
	ee.vmul.s16	q1, q1, q7
	ee.vadds.s16	q0, q0, q1
	ee.cmul.s16	q3, q0, q2, 2
	ee.cmul.s16	q3, q0, q2, 3
	ee.vst.128.ip	q0, a4, 16
	ee.vmin.s16	q3, q3, q6
	ee.vmax.s16	q3, q3, q5
	ee.vst.128.ip	q3, a5, 16
.Lequal_end:
	retw
	.size	nr_s3_equal, . - nr_s3_equal

	/* ring(h a2, z a3, out a4, ring a5) */
	.align	4
	.global	nr_s3_ring
	.type	nr_s3_ring, @function
nr_s3_ring:
	entry	a1, 48
	movi	a8, 13
	wsr.sar	a8
	movi	a8, TOP
	s16i	a8, a1, 0
	s16i	a5, a1, 2
	neg	a8, a8
	s16i	a8, a1, 4
	mov	a8, a1
	ee.vldbc.16.ip	q6, a8, 2
	ee.vldbc.16.ip	q7, a8, 2
	ee.vldbc.16.ip	q5, a8, 2
	ee.zero.q	q4
	movi	a8, 14
	loopgtz	a8, .Lring_end
	ee.vld.128.ip	q0, a2, 16
	ee.vld.128.ip	q2, a3, 16
	ee.cmul.s16	q1, q0, q0, 2
	ee.cmul.s16	q1, q0, q0, 3
	ee.vsubs.s16	q3, q4, q2
	ee.vmax.s16	q2, q2, q3
	ee.cmul.s16	q1, q1, q7, 0
	ee.cmul.s16	q1, q1, q7, 1
	ee.vsubs.s16	q1, q1, q2
	ee.vmin.s16	q1, q1, q6
	ee.vmax.s16	q1, q1, q5
	ee.vst.128.ip	q1, a4, 16
.Lring_end:
	retw
	.size	nr_s3_ring, . - nr_s3_ring

	/* flip(soft a2, bits a3, pairs a4) */
	.align	4
	.global	nr_s3_flip
	.type	nr_s3_flip, @function
nr_s3_flip:
	entry	a1, 32
	movi	a8, bit_const
	ee.vld.128.ip	q6, a8, 16
	ee.vld.128.ip	q7, a8, 16
	loopgtz	a4, .Lflip_end
	ee.vldbc.16.ip	q0, a3, 2
	ee.vld.128.ip	q2, a2, 16
	ee.vld.128.ip	q3, a2, -16
	ee.andq	q1, q0, q6
	ee.andq	q0, q0, q7
	ee.vcmp.eq.s16	q1, q1, q6
	ee.vcmp.eq.s16	q0, q0, q7
	ee.xorq	q2, q2, q1
	ee.xorq	q3, q3, q0
	ee.vsubs.s16	q2, q2, q1
	ee.vsubs.s16	q3, q3, q0
	ee.vst.128.ip	q2, a2, 16
	ee.vst.128.ip	q3, a2, 16
.Lflip_end:
	retw
	.size	nr_s3_flip, . - nr_s3_flip

	.section .rodata
	.align	4
	.global	nr_kernels_s3
	.type	nr_kernels_s3, @object
nr_kernels_s3:
	.word	nr_s3_step1, nr_s3_step2, nr_s3_corr, nr_s3_dots, nr_s3_turn, nr_s3_fft, nr_s3_equal, nr_s3_ring, nr_s3_flip, nr_s3_up
	.size	nr_kernels_s3, . - nr_kernels_s3
