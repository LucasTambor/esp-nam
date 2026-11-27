/*
 * RISC-V 128-bit Processor Instruction Extensions (Xesppie) int16 WaveNet A2 kernels:
 *   1. 8-channel A2-Full (AoS, 8 channels across 8 SIMD lanes per frame)
 *   2. 3-channel A2-Lite (SoA planar, 8 consecutive frames across 8 SIMD lanes)
 *
 * PIE GP register constraint (ESP32-P4 TRM):
 *   Allowed in esp.* instructions: s0-s1 (x8-x9), a0-a5 (x10-x15), s8-s11 (x24-x27), t3-t6 (x28-x31).
 *   Hardware loop (esp.lp.setup) is intentionally avoided due to SOC_CPU_HAS_HWLOOP_STATE_BUG.
 */

    .section .iram1, "ax"
    .option norvc
    .balign 4

/* ============================================================================
 * 1. 8-Channel A2-Full Kernels (AoS: 8 channels per frame)
 * ============================================================================
 *
 * struct NamRiscvFullConvArgs {
 *   0: const int16_t *hist_base;        // &L.history[(base + begin) * 8]
 *   4: const int16_t *conv_w;           // K * 64 int16 [k*64 + j_in*8 + i_out]
 *   8: const int64_t *conv_bias;        // int64_t[8] bias + rounding
 *  12: const int16_t *mixin_w;          // int16_t[8]
 *  16: const int16_t *cond_ptr;         // &cond_q[begin]
 *  20: int16_t       *a_out;            // &a_scratch[begin * 8]
 *  24: int32_t        K;                // 6 or 15
 *  28: int32_t        tap_stride_bytes; // D * 16
 *  32: int32_t        shift_z;          // right shift (1..30)
 *  36: int32_t        frames;           // slice length (> 0)
 * };
 */
    .global nam_riscv_a2_full_conv_leaky_slice
    .type   nam_riscv_a2_full_conv_leaky_slice, @function
nam_riscv_a2_full_conv_leaky_slice:
    lw      t1, 36(a0)
    blez    t1, .Lfull_conv_ret

    addi    sp, sp, -48
    sw      s0,  0(sp)
    sw      s1,  4(sp)
    sw      s2,  8(sp)
    sw      s8, 12(sp)
    sw      s9, 16(sp)
    sw      s10, 20(sp)
    sw      s11, 24(sp)

    /* Configure CFG (vxrm = 0 floor rounding, misaligned load/store enabled) and SAR = 18. */
    esp.movx.r.cfg  t6
    li      t0, -241            /* ~0xF0 */
    and     t6, t6, t0
    ori     t6, t6, 3
    esp.movx.w.cfg  t6

    li      t6, 18
    esp.movx.w.sar  t6

    /* Broadcast q7 = 0 and q6 = 2621 (2621 / 2^18 = 0.00999832 ~= 0.01 LeakyReLU slope). */
    sh      zero, 32(sp)
    li      t0, 2621
    sh      t0, 34(sp)
    addi    a5, sp, 32
    esp.vldbc.16.ip q7, a5, 2
    esp.vldbc.16.ip q6, a5, 0

    /* Load kernel arguments. */
    lw      t2,  0(a0)          /* hist_base */
    lw      a1,  4(a0)          /* conv_w */
    lw      s1,  8(a0)          /* conv_bias */
    lw      t3, 12(a0)          /* mixin_w */
    lw      s8, 16(a0)          /* cond_ptr */
    lw      s11, 20(a0)         /* a_out */
    lw      s2, 24(a0)          /* K */
    lw      s9, 28(a0)          /* tap_stride_bytes = D * 16 */
    lw      s10, 32(a0)         /* shift_z */

    /* q5 = mixin_w[0..7] kept resident across all frames. */
    esp.vld.128.ip  q5, t3, 0

    /* s0 = &hist[(base + begin - (K - 1) * D) * 8] = oldest tap for frame 0. */
    addi    t0, s2, -1
    mul     t0, t0, s9
    sub     s0, t2, t0

.Lfull_conv_frame_loop:
    /* 1. Preload 8 x 64-bit bias + rounding into QACC. */
    mv      t3, s1
    esp.ld.qacc.l.l.128.ip  t3, 16
    esp.ld.qacc.l.h.128.ip  t3, 16
    esp.ld.qacc.h.l.128.ip  t3, 16
    esp.ld.qacc.h.h.128.ip  t3, 16

    /* 2. Accumulate cond_q[f] * mixin_w[0..7]. */
    esp.vldbc.16.ip     q0, s8, 2
    esp.vmulas.s16.qacc q0, q5

    /* 3. Accumulate K dilated 8x8 taps. */
    mv      t4, s0
    mv      t5, a1
    mv      t0, s2

.Lfull_conv_tap_loop:
    mv      t3, t4
    esp.vldbc.16.ip                 q0, t3, 2
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, t3, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, t3, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, t3, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, t3, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, t3, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, t3, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, t3, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc             q0, q1

    add     t4, t4, s9
    addi    t0, t0, -1
    bnez    t0, .Lfull_conv_tap_loop

    /* 4. Right-shift + saturate QACC -> int16[8], apply LeakyReLU(0.01), store a_out[f, 0..7]. */
    esp.srcmb.s16.qacc  q2, s10, 1
    esp.vmax.s16        q3, q2, q7
    esp.vmin.s16        q4, q2, q7
    esp.vmul.s16        q4, q4, q6
    esp.vadd.s16        q2, q3, q4
    esp.vst.128.ip      q2, s11, 16

    addi    s0, s0, 16
    addi    t1, t1, -1
    bnez    t1, .Lfull_conv_frame_loop

    lw      s0,  0(sp)
    lw      s1,  4(sp)
    lw      s2,  8(sp)
    lw      s8, 12(sp)
    lw      s9, 16(sp)
    lw      s10, 20(sp)
    lw      s11, 24(sp)
    addi    sp, sp, 48
.Lfull_conv_ret:
    ret
    .size   nam_riscv_a2_full_conv_leaky_slice, .-nam_riscv_a2_full_conv_leaky_slice


/*
 * struct NamRiscvFullResArgs {
 *   0: const int16_t *a_in;        // &a_scratch[begin * 8]
 *   4: int16_t       *layer_in;    // &layer_in[begin * 8] (in-place x_li -> x_{li+1})
 *   8: const int16_t *l1x1_w;      // int16_t[64] [j_in*8 + i_out]
 *  12: const int64_t *l1x1_bias;   // int64_t[8] bias + rounding
 *  16: int32_t        res_scale_q; // int16_t residual scale factor
 *  20: int32_t        shift_1x1;   // right shift (1..30)
 *  24: int32_t        frames;      // slice length (> 0)
 * };
 */
    .balign 4
    .global nam_riscv_a2_full_l1x1_residual_slice
    .type   nam_riscv_a2_full_l1x1_residual_slice, @function
nam_riscv_a2_full_l1x1_residual_slice:
    lw      t1, 24(a0)
    blez    t1, .Lfull_res_ret

    addi    sp, sp, -32
    sw      s0,  0(sp)
    sw      s1,  4(sp)
    sw      s8,  8(sp)
    sw      s9, 12(sp)
    sw      s10, 16(sp)

    lw      s0,  0(a0)          /* a_in */
    lw      s1,  4(a0)          /* layer_in */
    lw      s8,  8(a0)          /* l1x1_w */
    lw      s9, 12(a0)          /* l1x1_bias */
    lw      t0, 16(a0)          /* res_scale_q */
    lw      s10, 20(a0)         /* shift_1x1 */

    esp.movx.r.cfg  t6
    li      t2, -241            /* ~0xF0: vxrm = 0 floor rounding */
    and     t6, t6, t2
    ori     t6, t6, 3
    esp.movx.w.cfg  t6

    sh      t0, 24(sp)
    addi    a5, sp, 24
    esp.vldbc.16.ip q7, a5, 0   /* q7 = [res_scale_q x 8] */

.Lfull_res_frame_loop:
    /* 1. Preload 8 x 64-bit l1x1_bias + rounding into QACC. */
    mv      t3, s9
    esp.ld.qacc.l.l.128.ip  t3, 16
    esp.ld.qacc.l.h.128.ip  t3, 16
    esp.ld.qacc.h.l.128.ip  t3, 16
    esp.ld.qacc.h.h.128.ip  t3, 16

    /* 2. Rescale residual x_li[f, 0..7] into QACC (imm = 0 keeps s1 at &layer_in[f]). */
    esp.vld.128.ip      q2, s1, 0
    esp.vmulas.s16.qacc q2, q7

    /* 3. 8x8 1x1 matrix multiply: a_in[f, 0..7] * l1x1_w. */
    mv      t5, s8
    esp.vldbc.16.ip                 q0, s0, 2
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, s0, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, s0, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, s0, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, s0, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, s0, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, s0, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc.ldbc.incp   q0, s0, q0, q1
    esp.vld.128.ip                  q1, t5, 16
    esp.vmulas.s16.qacc             q0, q1

    /* 4. Shift + saturate -> store x_{li+1}[f, 0..7] and advance s1 += 16. */
    esp.srcmb.s16.qacc  q2, s10, 1
    esp.vst.128.ip      q2, s1, 16

    addi    t1, t1, -1
    bnez    t1, .Lfull_res_frame_loop

    lw      s0,  0(sp)
    lw      s1,  4(sp)
    lw      s8,  8(sp)
    lw      s9, 12(sp)
    lw      s10, 16(sp)
    addi    sp, sp, 32
.Lfull_res_ret:
    ret
    .size   nam_riscv_a2_full_l1x1_residual_slice, .-nam_riscv_a2_full_l1x1_residual_slice


/* ============================================================================
 * 2. 3-Channel A2-Lite Kernels (SoA Planar: 8 consecutive frames per QACC pass)
 * ============================================================================
 *
 * struct NamRiscvLiteConvArgs {
 *   0: const int16_t *hist_c0;       // &L.hist[0][base + begin]
 *   4: const int16_t *hist_c1;       // &L.hist[1][base + begin]
 *   8: const int16_t *hist_c2;       // &L.hist[2][base + begin]
 *  12: const int16_t *conv_w;        // int16_t[3][K][3] in [i_out][k][j_in] order
 *  16: const int64_t *conv_bias_rep; // int64_t[3][8], each channel bias+round replicated x8
 *  20: const int16_t *mixin_w;       // int16_t[4] ([mw0, mw1, mw2, 0])
 *  24: const int16_t *cond_ptr;      // &cond_q[begin]
 *  28: int16_t       *a_out_c0;      // &a_scratch[0][begin]
 *  32: int16_t       *a_out_c1;      // &a_scratch[1][begin]
 *  36: int16_t       *a_out_c2;      // &a_scratch[2][begin]
 *  40: int32_t        K;             // 6 or 15
 *  44: int32_t        tap_stride_b;  // D * 2 bytes
 *  48: int32_t        shift_z;       // right shift (1..30)
 *  52: int32_t        groups8;       // frames / 8 (> 0)
 * };
 */
.macro LITE_CONV_ONE_CH out_ptr
    /* 1. Preload 8 x 64-bit replicated bias+round into QACC (advances s9 += 64). */
    esp.ld.qacc.l.l.128.ip  s9, 16
    esp.ld.qacc.l.h.128.ip  s9, 16
    esp.ld.qacc.h.l.128.ip  s9, 16
    esp.ld.qacc.h.h.128.ip  s9, 16

    /* 2. Accumulate cond[f..f+7] * mixin_w[i_out] (advances a5 += 2). */
    esp.vldbc.16.ip         q0, a5, 2
    esp.vmulas.s16.qacc     q5, q0

    /* 3. Accumulate K dilated taps across 3 planar history rings (8 frames wide). */
    mv      t3, s0
    mv      t4, s1
    mv      s11, s8
    mv      t0, s2
1:
    esp.vld.128.ip          q1, t3, 0
    esp.vldbc.16.ip         q0, t5, 2
    esp.vmulas.s16.qacc     q1, q0

    esp.vld.128.ip          q1, t4, 0
    esp.vldbc.16.ip         q0, t5, 2
    esp.vmulas.s16.qacc     q1, q0

    esp.vld.128.ip          q1, s11, 0
    esp.vldbc.16.ip         q0, t5, 2
    esp.vmulas.s16.qacc     q1, q0

    add     t3, t3, s3
    add     t4, t4, s3
    add     s11, s11, s3
    addi    t0, t0, -1
    bnez    t0, 1b

    /* 4. Right-shift + saturate -> int16[8], branchless LeakyReLU(0.01), store 8 frames. */
    esp.srcmb.s16.qacc      q2, s10, 1
    esp.vmax.s16            q3, q2, q7
    esp.vmin.s16            q4, q2, q7
    esp.vmul.s16            q4, q4, q6
    esp.vadd.s16            q2, q3, q4
    esp.vst.128.ip          q2, \out_ptr, 16
.endm

    .balign 4
    .global nam_riscv_a2_lite_conv_leaky_slice
    .type   nam_riscv_a2_lite_conv_leaky_slice, @function
nam_riscv_a2_lite_conv_leaky_slice:
    lw      t1, 52(a0)
    blez    t1, .Llite_conv_ret

    addi    sp, sp, -64
    sw      s0,  0(sp)
    sw      s1,  4(sp)
    sw      s2,  8(sp)
    sw      s3, 12(sp)
    sw      s4, 16(sp)
    sw      s5, 20(sp)
    sw      s8, 24(sp)
    sw      s9, 28(sp)
    sw      s10, 32(sp)
    sw      s11, 36(sp)

    /* Configure CFG (vxrm = 0 floor rounding, misaligned load/store enabled) and SAR = 18. */
    esp.movx.r.cfg  t6
    li      t0, -241            /* ~0xF0 */
    and     t6, t6, t0
    ori     t6, t6, 3
    esp.movx.w.cfg  t6

    li      t6, 18
    esp.movx.w.sar  t6

    /* Broadcast q7 = 0 and q6 = 2621 (LeakyReLU 0.01 slope). */
    sh      zero, 48(sp)
    li      t0, 2621
    sh      t0, 50(sp)
    addi    a5, sp, 48
    esp.vldbc.16.ip q7, a5, 2
    esp.vldbc.16.ip q6, a5, 0

    /* Compute oldest tap byte offset: (K - 1) * tap_stride_b. */
    lw      s2, 40(a0)          /* K */
    lw      s3, 44(a0)          /* tap_stride_b = D * 2 */
    addi    t0, s2, -1
    mul     t0, t0, s3

    lw      a6,  0(a0)
    sub     s0, a6, t0          /* oldest tap ptr for plane 0 */
    lw      a6,  4(a0)
    sub     s1, a6, t0          /* oldest tap ptr for plane 1 */
    lw      a6,  8(a0)
    sub     s8, a6, t0          /* oldest tap ptr for plane 2 */

    lw      s4, 12(a0)          /* conv_w */
    lw      s5, 16(a0)          /* conv_bias_rep */
    lw      t2, 20(a0)          /* mixin_w */
    lw      a1, 24(a0)          /* cond_ptr */
    lw      a2, 28(a0)          /* a_out_c0 */
    lw      a3, 32(a0)          /* a_out_c1 */
    lw      a4, 36(a0)          /* a_out_c2 */
    lw      s10, 48(a0)         /* shift_z */

.Llite_conv_group_loop:
    /* Load 8 conditioning samples cond_q[f..f+7] once for all 3 output channels. */
    esp.vld.128.ip  q5, a1, 16

    mv      t5, s4
    mv      s9, s5
    mv      a5, t2

    LITE_CONV_ONE_CH a2
    LITE_CONV_ONE_CH a3
    LITE_CONV_ONE_CH a4

    addi    s0, s0, 16
    addi    s1, s1, 16
    addi    s8, s8, 16
    addi    t1, t1, -1
    bnez    t1, .Llite_conv_group_loop

    lw      s0,  0(sp)
    lw      s1,  4(sp)
    lw      s2,  8(sp)
    lw      s3, 12(sp)
    lw      s4, 16(sp)
    lw      s5, 20(sp)
    lw      s8, 24(sp)
    lw      s9, 28(sp)
    lw      s10, 32(sp)
    lw      s11, 36(sp)
    addi    sp, sp, 64
.Llite_conv_ret:
    ret
    .size   nam_riscv_a2_lite_conv_leaky_slice, .-nam_riscv_a2_lite_conv_leaky_slice


/*
 * struct NamRiscvLiteResArgs {
 *   0: const int16_t *a_in_c0;       // &a_scratch[0][begin]
 *   4: const int16_t *a_in_c1;       // &a_scratch[1][begin]
 *   8: const int16_t *a_in_c2;       // &a_scratch[2][begin]
 *  12: int16_t       *lin_c0;        // &layer_in[0][begin] (in-place x_li -> x_{li+1})
 *  16: int16_t       *lin_c1;        // &layer_in[1][begin]
 *  20: int16_t       *lin_c2;        // &layer_in[2][begin]
 *  24: const int16_t *l1x1_w;        // int16_t[3][3] in [c_out][j_in] order
 *  28: const int64_t *l1x1_bias_rep; // int64_t[3][8], replicated x8
 *  32: int32_t        res_scale_q;   // int16_t residual scale factor
 *  36: int32_t        shift_1x1;     // right shift (1..30)
 *  40: int32_t        groups8;       // frames / 8 (> 0)
 * };
 */
.macro LITE_RES_ONE_CH lin_ptr
    esp.ld.qacc.l.l.128.ip  s9, 16
    esp.ld.qacc.l.h.128.ip  s9, 16
    esp.ld.qacc.h.l.128.ip  s9, 16
    esp.ld.qacc.h.h.128.ip  s9, 16

    esp.vld.128.ip          q1, \lin_ptr, 0
    esp.vmulas.s16.qacc     q1, q7

    esp.vldbc.16.ip         q0, t5, 2
    esp.vmulas.s16.qacc     q2, q0
    esp.vldbc.16.ip         q0, t5, 2
    esp.vmulas.s16.qacc     q3, q0
    esp.vldbc.16.ip         q0, t5, 2
    esp.vmulas.s16.qacc     q4, q0

    esp.srcmb.s16.qacc      q1, s10, 1
    esp.vst.128.ip          q1, \lin_ptr, 16
.endm

    .balign 4
    .global nam_riscv_a2_lite_l1x1_residual_slice
    .type   nam_riscv_a2_lite_l1x1_residual_slice, @function
nam_riscv_a2_lite_l1x1_residual_slice:
    lw      t1, 40(a0)
    blez    t1, .Llite_res_ret

    addi    sp, sp, -48
    sw      s0,  0(sp)
    sw      s1,  4(sp)
    sw      s2,  8(sp)
    sw      s3, 12(sp)
    sw      s8, 16(sp)
    sw      s9, 20(sp)
    sw      s10, 24(sp)

    lw      s0,  0(a0)          /* a_in_c0 */
    lw      s1,  4(a0)          /* a_in_c1 */
    lw      s8,  8(a0)          /* a_in_c2 */
    lw      a1, 12(a0)          /* lin_c0 */
    lw      a2, 16(a0)          /* lin_c1 */
    lw      a3, 20(a0)          /* lin_c2 */
    lw      s2, 24(a0)          /* l1x1_w */
    lw      s3, 28(a0)          /* l1x1_bias_rep */
    lw      t0, 32(a0)          /* res_scale_q */
    lw      s10, 36(a0)         /* shift_1x1 */

    esp.movx.r.cfg  t6
    li      t2, -241            /* ~0xF0: vxrm = 0 floor rounding, misaligned enabled */
    and     t6, t6, t2
    ori     t6, t6, 3
    esp.movx.w.cfg  t6

    sh      t0, 32(sp)
    addi    a5, sp, 32
    esp.vldbc.16.ip q7, a5, 0   /* q7 = [res_scale_q x 8] */

.Llite_res_group_loop:
    /* Load 8 frames of activations a0, a1, a2 once for all 3 output channels. */
    esp.vld.128.ip  q2, s0, 16
    esp.vld.128.ip  q3, s1, 16
    esp.vld.128.ip  q4, s8, 16

    mv      t5, s2
    mv      s9, s3

    LITE_RES_ONE_CH a1
    LITE_RES_ONE_CH a2
    LITE_RES_ONE_CH a3

    addi    t1, t1, -1
    bnez    t1, .Llite_res_group_loop

    lw      s0,  0(sp)
    lw      s1,  4(sp)
    lw      s2,  8(sp)
    lw      s3, 12(sp)
    lw      s8, 16(sp)
    lw      s9, 20(sp)
    lw      s10, 24(sp)
    addi    sp, sp, 48
.Llite_res_ret:
    ret
    .size   nam_riscv_a2_lite_l1x1_residual_slice, .-nam_riscv_a2_lite_l1x1_residual_slice
