/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* From 16 MS/s to the packet's start, with the ESP32-S3's vector instructions (its technical
 * reference manual, chapter 1). What each does: nr_kernels.h; lane by lane: nr_kernels_c.c. */

	.section .dram1.nr_s3, "aw"
	.align	16
step1_const:
	.short	3, 3, -2, 2, -1, -1, 0, 0		/* the triangle's falling half, with j^k */
	.short	1, 1, -2, 2, -3, -3, 4, -4		/* its rising half */
	.short	64, 4096, 64, 4096, 64, 4096, 64, 4096	/* q << 6 is there; i another 6 up */
times_j:
	.short	0, 1, 0, 1, 0, 1, 0, 1

	.section .iram1.nr_s3, "ax"

	/* step1(words a2, re a3, im a4, rounds a5, last a6) */
	.align	4
	.global	nr_s3_step1
	.type	nr_s3_step1, @function
nr_s3_step1:
	entry	a1, 32
	movi	a8, 8
	wur.sar_byte	a8
	movi	a8, 6
	wsr.sar	a8
	movi	a8, step1_const
	ee.vld.128.ip	q5, a8, 16
	ee.vld.128.ip	q6, a8, 16
	ee.vld.128.ip	q7, a8, 16
	loopgtz	a5, .Lstep1_end
	ee.vld.128.ip	q0, a6, 0
	ee.vmul.s16	q0, q0, q6
	ee.vld.128.ip	q4, a2, 16
	ee.vsl.32	q4, q4
	ee.vmul.s16	q4, q4, q7
	ee.vmul.s16	q1, q4, q6
	ee.vmul.s16	q4, q4, q5
	ee.vadds.s16	q0, q0, q4
	ee.vld.128.ip	q4, a2, 16
	ee.vsl.32	q4, q4
	ee.vmul.s16	q4, q4, q7
	ee.vmul.s16	q2, q4, q6
	ee.vmul.s16	q4, q4, q5
	ee.vadds.s16	q1, q1, q4
	ee.vld.128.ip	q4, a2, 16
	ee.vsl.32	q4, q4
	ee.vmul.s16	q4, q4, q7
	ee.vmul.s16	q3, q4, q6
	ee.vmul.s16	q4, q4, q5
	ee.vadds.s16	q2, q2, q4
	ee.vld.128.ip	q4, a2, 16
	ee.vsl.32	q4, q4
	ee.vmul.s16	q4, q4, q7
	ee.vst.128.ip	q4, a6, 0
	ee.vmul.s16	q4, q4, q5
	ee.vadds.s16	q3, q3, q4
	ee.vunzip.32	q0, q1
	ee.vunzip.32	q2, q3
	ee.vunzip.32	q0, q2
	ee.vunzip.32	q1, q3
	ee.vadds.s16	q0, q0, q2
	ee.vadds.s16	q1, q1, q3
	ee.vunzip.16	q0, q1
	ee.src.q	q1, q1, q1
	ee.vadds.s16	q0, q0, q1
	ee.vst.l.64.ip	q0, a4, 8
	ee.vst.h.64.ip	q0, a3, 8
.Lstep1_end:
	retw
	.size	nr_s3_step1, . - nr_s3_step1

	/* step2(re a2, im a3, coef a4, step a5, out a6, n a7) */
	.align	4
	.global	nr_s3_step2
	.type	nr_s3_step2, @function
nr_s3_step2:
	entry	a1, 32
	movi	a10, 15
	loopgtz	a7, .Lstep2_end
	ee.vld.128.ip	q5, a4, 16
	ee.vld.128.ip	q6, a4, 16
	ee.vld.128.ip	q7, a4, 16
	mov	a8, a2
	ee.ld.128.usar.ip	q0, a8, 16
	ee.vld.128.ip	q1, a8, 16
	ee.zero.accx
	ee.src.q.ld.ip	q2, a8, 16, q0, q1	/* each puts one vector in place and loads one */
	ee.vmulas.s16.accx.ld.ip.qup	q3, a8, 0, q0, q5, q1, q2
	ee.vmulas.s16.accx.ld.ip.qup	q4, a8, 0, q1, q6, q2, q3
	ee.vmulas.s16.accx	q2, q7
	ee.srs.accx	a9, a10, 0
	clamps	a9, a9, 15
	s16i	a9, a6, 0
	mov	a8, a3
	ee.ld.128.usar.ip	q0, a8, 16
	ee.vld.128.ip	q1, a8, 16
	ee.zero.accx
	ee.src.q.ld.ip	q2, a8, 16, q0, q1	/* each puts one vector in place and loads one */
	ee.vmulas.s16.accx.ld.ip.qup	q3, a8, 0, q0, q5, q1, q2
	ee.vmulas.s16.accx.ld.ip.qup	q4, a8, 0, q1, q6, q2, q3
	ee.vmulas.s16.accx	q2, q7
	ee.srs.accx	a9, a10, 0
	clamps	a9, a9, 15
	s16i	a9, a6, 2
	l8ui	a8, a5, 0
	addi	a5, a5, 1
	addi	a6, a6, 4
	add	a2, a2, a8
	add	a3, a3, a8
.Lstep2_end:
	retw
	.size	nr_s3_step2, . - nr_s3_step2

	/* corr(x a2, out a3, n a4) */
	.align	4
	.global	nr_s3_corr
	.type	nr_s3_corr, @function
nr_s3_corr:
	entry	a1, 32
	movi	a8, 0
	wsr.sar	a8
	movi	a8, times_j
	ee.vld.128.ip	q7, a8, 0
	movi	a10, 6
	addi	a6, a2, 64
	loopgtz	a4, .Lcorr_end
	ee.vld.128.ip	q0, a2, 16
	ee.vld.128.ip	q1, a6, 16
	ee.zero.accx
	ee.vmulas.s16.accx	q0, q1
	ee.cmul.s16	q2, q0, q7, 0
	ee.cmul.s16	q2, q0, q7, 1
	ee.srs.accx	a8, a10, 0
	s32i	a8, a3, 0
	ee.zero.accx
	ee.vmulas.s16.accx	q2, q1
	ee.srs.accx	a8, a10, 0
	s32i	a8, a3, 4
	ee.zero.accx
	ee.vmulas.s16.accx	q0, q0
	ee.srs.accx	a8, a10, 0
	s32i	a8, a3, 8
	addi	a3, a3, 12
.Lcorr_end:
	retw
	.size	nr_s3_corr, . - nr_s3_corr

	/* dots(u a2, step a3, ab a4, n a5, out a6, count a7) */
	.align	4
	.global	nr_s3_dots
	.type	nr_s3_dots, @function
nr_s3_dots:
	entry	a1, 32
	movi	a8, 14
.Ldots_next:
	mov	a10, a4
	mov	a9, a2
	ee.ld.128.usar.ip	q0, a9, 16
	ee.zero.accx
	loopgtz	a5, .Ldots0
	ee.vld.128.ip	q1, a9, 16
	ee.vld.128.ip	q3, a10, 16
	ee.src.q	q2, q0, q1
	ee.orq	q0, q1, q1
	ee.vmulas.s16.accx	q2, q3
.Ldots0:
	ee.srs.accx	a11, a8, 0
	s32i	a11, a6, 0
	mov	a9, a2
	ee.ld.128.usar.ip	q0, a9, 16
	ee.zero.accx
	loopgtz	a5, .Ldots1
	ee.vld.128.ip	q1, a9, 16
	ee.vld.128.ip	q3, a10, 16
	ee.src.q	q2, q0, q1
	ee.orq	q0, q1, q1
	ee.vmulas.s16.accx	q2, q3
.Ldots1:
	ee.srs.accx	a11, a8, 0
	s32i	a11, a6, 4
	addi	a6, a6, 8
	add	a2, a2, a3
	addi	a7, a7, -1
	bnez	a7, .Ldots_next
	retw
	.size	nr_s3_dots, . - nr_s3_dots
