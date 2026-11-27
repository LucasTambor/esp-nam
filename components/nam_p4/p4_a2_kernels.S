/*
 * ESP32-P4 128-bit RISC-V PIE (Xesppie) int16 kernels for 8-channel WaveNet A2-Full.
 * Derived cleanly from MIT NeuralAmpModelerCore A2 layer equations.
 *
 * PIE GP register constraint (ESP32-P4 TRM):
 *   Allowed in esp.* instructions: s0-s1 (x8-x9), a0-a5 (x10-x15), s8-s11 (x24-x27), t3-t6 (x28-x31).
 */

    .section .iram1, "ax"
    .option norvc
    .balign 4

/*
 * void nam_p4_conv_leaky_slice(const NamP4ConvArgs *args)
 *
 * struct NamP4ConvArgs {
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
    .global nam_p4_conv_leaky_slice
    .type   nam_p4_conv_leaky_slice, @function
nam_p4_conv_leaky_slice:
    lw      t1, 36(a0)
    blez    t1, .Lconv_ret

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

.Lconv_frame_loop:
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

.Lconv_tap_loop:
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
    bnez    t0, .Lconv_tap_loop

    /* 4. Right-shift + saturate QACC -> int16[8], apply LeakyReLU(0.01), store a_out[f, 0..7]. */
    esp.srcmb.s16.qacc  q2, s10, 1
    esp.vmax.s16        q3, q2, q7
    esp.vmin.s16        q4, q2, q7
    esp.vmul.s16        q4, q4, q6
    esp.vadd.s16        q2, q3, q4
    esp.vst.128.ip      q2, s11, 16

    addi    s0, s0, 16
    addi    t1, t1, -1
    bnez    t1, .Lconv_frame_loop

    lw      s0,  0(sp)
    lw      s1,  4(sp)
    lw      s2,  8(sp)
    lw      s8, 12(sp)
    lw      s9, 16(sp)
    lw      s10, 20(sp)
    lw      s11, 24(sp)
    addi    sp, sp, 48
.Lconv_ret:
    ret
    .size   nam_p4_conv_leaky_slice, .-nam_p4_conv_leaky_slice


/*
 * void nam_p4_l1x1_residual_slice(const NamP4ResArgs *args)
 *
 * struct NamP4ResArgs {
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
    .global nam_p4_l1x1_residual_slice
    .type   nam_p4_l1x1_residual_slice, @function
nam_p4_l1x1_residual_slice:
    lw      t1, 24(a0)
    blez    t1, .Lres_ret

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

.Lres_frame_loop:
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
    bnez    t1, .Lres_frame_loop

    lw      s0,  0(sp)
    lw      s1,  4(sp)
    lw      s8,  8(sp)
    lw      s9, 12(sp)
    lw      s10, 16(sp)
    addi    sp, sp, 32
.Lres_ret:
    ret
    .size   nam_p4_l1x1_residual_slice, .-nam_p4_l1x1_residual_slice
