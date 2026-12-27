/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* The turbo decoder's inner loops with the ESP32-S3's vector instructions (its technical reference
 * manual, chapter 1). What each does: nr_turbo_kernels.h; lane by lane: nr_turbo_c.c. */

	.section .iram1.nr_turbo, "ax"

	/* beta(x a2, z a3, beta a4, k a5, const a6) */
	.align	4
	.global	nr_turbo_s3_beta
	.type	nr_turbo_s3_beta, @function
nr_turbo_s3_beta:
	entry	a1, 32
	movi	a7, 0
	wsr.sar	a7
	movi	a7, -2
	ee.vld.128.ip	q6, a6, 16	/* KC_SXB */
	ee.vld.128.ip	q7, a6, 16	/* KC_SZB */
	ee.vld.128.ip	q0, a4, -16
	loopgtz	a5, .Lbeta_end
	ee.vldbc.16.xp	q2, a2, a7
	ee.vldbc.16.xp	q3, a3, a7
	ee.vmul.s16	q2, q2, q6
	ee.vmul.s16	q3, q3, q7
	ee.orq		q1, q0, q0
	ee.vadds.s16	q2, q2, q3	/* g */
	ee.vzip.16	q0, q1		/* states 0 0 1 1 2 2 3 3, and 4 4 5 5 6 6 7 7 */
	ee.vadds.s16	q0, q0, q2
	ee.vsubs.s16	q1, q1, q2
	ee.vmax.s16	q0, q0, q1
	ee.vst.128.ip	q0, a4, 0
	ee.vldbc.16	q4, a4		/* less state 0 */
	ee.vsubs.s16	q0, q0, q4
	ee.vst.128.ip	q0, a4, -16
.Lbeta_end:
	retw
	.size	nr_turbo_s3_beta, . - nr_turbo_s3_beta

	/* alpha(x a2, z a3, beta a4, k a5, const a6) */
	.align	4
	.global	nr_turbo_s3_alpha
	.type	nr_turbo_s3_alpha, @function
nr_turbo_s3_alpha:
	entry	a1, 48
	movi	a7, 0
	wsr.sar	a7
	movi	a7, 2
	addi	a6, a6, 32
	ee.vld.128.ip	q5, a6, 16	/* KC_SXA */
	ee.vld.128.ip	q6, a6, 16	/* KC_SZA */
	ee.vld.128.ip	q7, a6, 16	/* KC_ONE_BIT */
	ee.vld.128.ip	q0, a6, 16	/* KC_START */
	addi	a8, a4, 16		/* beta of the next step */
	addi	a9, a1, 16
	loopgtz	a5, .Lalpha_end
	ee.vldbc.16.xp	q1, a2, a7
	ee.vldbc.16.xp	q3, a3, a7
	ee.vmul.s16	q1, q1, q5
	ee.vmul.s16	q3, q3, q6
	ee.orq		q2, q0, q0
	ee.vadds.s16	q1, q1, q3	/* g */
	ee.vunzip.16	q0, q2		/* even states twice, odd states twice */
	ee.vadds.s16	q0, q0, q1	/* p */
	ee.vsubs.s16	q2, q2, q1	/* q */
	ee.vmax.s16	q4, q0, q2	/* the next alpha */
	ee.xorq		q3, q0, q2	/* change p and q where p is a 1 */
	ee.andq		q3, q3, q7
	ee.xorq		q0, q0, q3
	ee.xorq		q2, q2, q3
	ee.vld.128.ip	q3, a8, 16
	ee.vst.128.ip	q4, a9, 0
	ee.vadds.s16	q0, q0, q3
	ee.vadds.s16	q2, q2, q3
	ee.vzip.16	q0, q2
	ee.vmax.s16	q0, q0, q2
	ee.vst.128.ip	q0, a4, 16
	ee.vldbc.16	q3, a9
	ee.vsubs.s16	q0, q4, q3
.Lalpha_end:
	retw
	.size	nr_turbo_s3_alpha, . - nr_turbo_s3_alpha

	/* llr(pairs a2, in a3, llr a4, ext a5, n a6, const a7) */
	.align	4
	.global	nr_turbo_s3_llr
	.type	nr_turbo_s3_llr, @function
nr_turbo_s3_llr:
	entry	a1, 32
	movi	a8, 2
	wsr.sar	a8
	addi	a7, a7, 96		/* KC_TWO, KC_THREE */
	loopgtz	a6, .Lllr_end
	ee.vld.128.ip	q0, a2, 32	/* bits a c b d */
	ee.vld.128.ip	q1, a2, -16
	ee.vld.128.ip	q2, a2, 32
	ee.vld.128.ip	q3, a2, 16
	ee.vzip.32	q0, q1
	ee.vzip.32	q2, q3
	ee.vmax.s16	q0, q0, q1
	ee.vmax.s16	q2, q2, q3
	ee.vzip.32	q0, q2
	ee.vmax.s16	q0, q0, q2	/* {bit 0, bit 1} of a b c d */
	ee.vld.128.ip	q4, a2, 32
	ee.vld.128.ip	q1, a2, -16
	ee.vld.128.ip	q2, a2, 32
	ee.vld.128.ip	q3, a2, 16
	ee.vzip.32	q4, q1
	ee.vzip.32	q2, q3
	ee.vmax.s16	q4, q4, q1
	ee.vmax.s16	q2, q2, q3
	ee.vzip.32	q4, q2
	ee.vmax.s16	q4, q4, q2
	ee.vunzip.16	q0, q4
	ee.vsubs.s16	q0, q0, q4
	ee.vld.128.ip	q5, a7, 16
	ee.vld.128.ip	q6, a7, -16
	ee.vld.128.ip	q1, a3, 16
	ee.vmul.s16	q0, q0, q5
	ee.vsubs.s16	q1, q0, q1
	ee.vst.128.ip	q0, a4, 16
	ee.vmul.s16	q1, q1, q6
	ee.vst.128.ip	q1, a5, 16
.Lllr_end:
	retw
	.size	nr_turbo_s3_llr, . - nr_turbo_s3_llr

	/* add(a a2, b a3, out a4, n a5, const a6) */
	.align	4
	.global	nr_turbo_s3_add
	.type	nr_turbo_s3_add, @function
nr_turbo_s3_add:
	entry	a1, 32
	addmi	a6, a6, 256
	addi	a6, a6, -128
	ee.vld.128.ip	q6, a6, 16	/* KC_TOP */
	ee.vld.128.ip	q7, a6, 16	/* KC_BOTTOM */
	loopgtz	a5, .Ladd_end
	ee.vld.128.ip	q0, a2, 16
	ee.vld.128.ip	q1, a3, 16
	ee.vadds.s16	q0, q0, q1
	ee.vmin.s16	q0, q0, q6
	ee.vmax.s16	q0, q0, q7
	ee.vst.128.ip	q0, a4, 16
.Ladd_end:
	retw
	.size	nr_turbo_s3_add, . - nr_turbo_s3_add

	/* pack(llr a2, out a3, n a4, const a5) */
	.align	4
	.global	nr_turbo_s3_pack
	.type	nr_turbo_s3_pack, @function
nr_turbo_s3_pack:
	entry	a1, 32
	addmi	a5, a5, 256
	addi	a5, a5, -96
	ee.vld.128.ip	q6, a5, 16	/* KC_WEIGHT */
	ee.vld.128.ip	q7, a5, 16	/* KC_UNIT */
	ee.zero.q	q5
	movi	a7, 0
	loopgtz	a4, .Lpack_end
	ee.vld.128.ip	q0, a2, 16
	ee.zero.accx
	ee.vcmp.lt.s16	q0, q0, q5
	ee.andq		q0, q0, q6
	ee.vmulas.s16.accx	q0, q7
	ee.srs.accx	a8, a7, 0
	s8i	a8, a3, 0
	addi	a3, a3, 1
.Lpack_end:
	retw
	.size	nr_turbo_s3_pack, . - nr_turbo_s3_pack

	.section .rodata
	.align	4
	.global	nr_turbo_s3
	.type	nr_turbo_s3, @object
nr_turbo_s3:
	.word	nr_turbo_s3_beta, nr_turbo_s3_alpha, nr_turbo_s3_llr, nr_turbo_s3_add, nr_turbo_s3_pack
	.size	nr_turbo_s3, . - nr_turbo_s3
