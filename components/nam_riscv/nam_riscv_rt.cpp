#include "nam_riscv_internal.h"

#include <algorithm>
#include <cstring>

namespace nam_riscv_detail {

nam_riscv_parallel_runner_fn g_parallel_runner = nullptr;

namespace {

template <int C>
inline void run_head_slice_fixed(const float *__restrict w_all, const float *__restrict h_hist, float *__restrict out,
                                 int base, float hb, float hscale, int begin, int end)
{
    int f = begin;
    for (; f + 8 <= end; f += 8) {
        float acc0 = hb;
        float acc1 = hb;
        float acc2 = hb;
        float acc3 = hb;
        float acc4 = hb;
        float acc5 = hb;
        float acc6 = hb;
        float acc7 = hb;

        const size_t col0 = static_cast<size_t>(base + f - (kHeadKernelSize - 1));
        const float *__restrict col_base = h_hist + col0 * static_cast<size_t>(C);

        for (int c = 0; c < C; ++c) {
            const float *__restrict wp = w_all + static_cast<size_t>(c * kHeadKernelSize);
            const float *__restrict xp = col_base + static_cast<size_t>(c);

            float x0 = xp[0 * C];
            float x1 = xp[1 * C];
            float x2 = xp[2 * C];
            float x3 = xp[3 * C];
            float x4 = xp[4 * C];
            float x5 = xp[5 * C];
            float x6 = xp[6 * C];
            xp += 7 * C;

            for (int pass = 0; pass < 2; ++pass) {
                float w;
                float x7;

                x7 = xp[0 * C];
                w = wp[0];
                acc0 += w * x0;
                acc1 += w * x1;
                acc2 += w * x2;
                acc3 += w * x3;
                acc4 += w * x4;
                acc5 += w * x5;
                acc6 += w * x6;
                acc7 += w * x7;

                x0 = xp[1 * C];
                w = wp[1];
                acc0 += w * x1;
                acc1 += w * x2;
                acc2 += w * x3;
                acc3 += w * x4;
                acc4 += w * x5;
                acc5 += w * x6;
                acc6 += w * x7;
                acc7 += w * x0;

                x1 = xp[2 * C];
                w = wp[2];
                acc0 += w * x2;
                acc1 += w * x3;
                acc2 += w * x4;
                acc3 += w * x5;
                acc4 += w * x6;
                acc5 += w * x7;
                acc6 += w * x0;
                acc7 += w * x1;

                x2 = xp[3 * C];
                w = wp[3];
                acc0 += w * x3;
                acc1 += w * x4;
                acc2 += w * x5;
                acc3 += w * x6;
                acc4 += w * x7;
                acc5 += w * x0;
                acc6 += w * x1;
                acc7 += w * x2;

                x3 = xp[4 * C];
                w = wp[4];
                acc0 += w * x4;
                acc1 += w * x5;
                acc2 += w * x6;
                acc3 += w * x7;
                acc4 += w * x0;
                acc5 += w * x1;
                acc6 += w * x2;
                acc7 += w * x3;

                x4 = xp[5 * C];
                w = wp[5];
                acc0 += w * x5;
                acc1 += w * x6;
                acc2 += w * x7;
                acc3 += w * x0;
                acc4 += w * x1;
                acc5 += w * x2;
                acc6 += w * x3;
                acc7 += w * x4;

                x5 = xp[6 * C];
                w = wp[6];
                acc0 += w * x6;
                acc1 += w * x7;
                acc2 += w * x0;
                acc3 += w * x1;
                acc4 += w * x2;
                acc5 += w * x3;
                acc6 += w * x4;
                acc7 += w * x5;

                x6 = xp[7 * C];
                w = wp[7];
                acc0 += w * x7;
                acc1 += w * x0;
                acc2 += w * x1;
                acc3 += w * x2;
                acc4 += w * x3;
                acc5 += w * x4;
                acc6 += w * x5;
                acc7 += w * x6;

                xp += 8 * C;
                wp += 8;
            }
        }

        out[f + 0] = acc0 * hscale;
        out[f + 1] = acc1 * hscale;
        out[f + 2] = acc2 * hscale;
        out[f + 3] = acc3 * hscale;
        out[f + 4] = acc4 * hscale;
        out[f + 5] = acc5 * hscale;
        out[f + 6] = acc6 * hscale;
        out[f + 7] = acc7 * hscale;
    }

    for (; f < end; ++f) {
        const size_t col0 = static_cast<size_t>(base + f - (kHeadKernelSize - 1));
        const float *__restrict col_base = h_hist + col0 * static_cast<size_t>(C);
        float acc = hb;
        for (int c = 0; c < C; ++c) {
            const float *__restrict wp = w_all + static_cast<size_t>(c * kHeadKernelSize);
            const float *__restrict xp = col_base + static_cast<size_t>(c);
            for (int k = 0; k < kHeadKernelSize; ++k) {
                acc += wp[k] * xp[k * C];
            }
        }
        out[f] = acc * hscale;
    }
}

} // namespace

} // namespace nam_riscv_detail

void nam_riscv_set_parallel_runner(nam_riscv_parallel_runner_fn runner)
{
    nam_riscv_detail::g_parallel_runner = runner;
}

void nam_riscv_model::ring_write(int li, int num_frames)
{
    const NamRiscvLayerParams &ql = layers[static_cast<size_t>(li)];
    int wp = rt.write_pos[li];
    const int cols = static_cast<int>(ql.history_cols);
    const int keep = static_cast<int>(ql.max_lookback);

    if (channels == NAM_RISCV_CHANNELS_FULL) {
        int16_t *__restrict hist = ql.hist_p0;
        if (wp + num_frames > cols) {
            std::memmove(hist, hist + static_cast<size_t>(wp - keep) * 8u, static_cast<size_t>(keep) * 8u * sizeof(int16_t));
            wp = keep;
        }
        std::memcpy(hist + static_cast<size_t>(wp) * 8u, full_lin_q, static_cast<size_t>(num_frames) * 8u * sizeof(int16_t));
        rt.write_pos[li] = wp + num_frames;
    } else {
        int16_t *const planes[3] = {ql.hist_p0, ql.hist_p1, ql.hist_p2};
        if (wp + num_frames > cols) {
            for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
                std::memmove(planes[c], planes[c] + (wp - keep), static_cast<size_t>(keep) * sizeof(int16_t));
            }
            wp = keep;
        }
        for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
            std::memcpy(planes[c] + wp, lite_lin_q[c], static_cast<size_t>(num_frames) * sizeof(int16_t));
        }
        rt.write_pos[li] = wp + num_frames;
    }
}

void nam_riscv_model::head_ring_write(int num_frames)
{
    constexpr int keep = nam_riscv_detail::kHeadKernelSize - 1;
    int wp = rt.head_write_pos;
    if (wp + num_frames > head_history_cols) {
        std::memmove(head_history, head_history + static_cast<size_t>(wp - keep) * static_cast<size_t>(channels),
                     static_cast<size_t>(keep) * static_cast<size_t>(channels) * sizeof(float));
        wp = keep;
    }
    std::memcpy(head_history + static_cast<size_t>(wp) * static_cast<size_t>(channels), head_sum,
                static_cast<size_t>(num_frames) * static_cast<size_t>(channels) * sizeof(float));
    rt.head_write_pos = wp + num_frames;
}

void nam_riscv_model::slice_trampoline(void *ctx, int begin, int end)
{
    auto *self = static_cast<nam_riscv_model *>(ctx);
    const int li = self->rt.active_layer;
    if (li >= 0) {
        if (self->channels == NAM_RISCV_CHANNELS_FULL) {
            self->run_full_layer_slice(li, begin, end);
        } else {
            self->run_lite_layer_slice(li, begin, end);
        }
    } else {
        self->run_head_slice(begin, end);
    }
}

void nam_riscv_model::run_full_layer_slice(int li, int begin, int end)
{
    const NamRiscvLayerParams &ql = layers[static_cast<size_t>(li)];
    const int frames = end - begin;
    const int base = rt.write_pos[li] - rt.active_frames;

    NamRiscvFullConvArgs cargs = {
        .hist_base = ql.hist_p0 + static_cast<size_t>(base + begin) * 8u,
        .conv_w = ql.conv_w,
        .conv_bias = ql.conv_bias,
        .mixin_w = ql.mixin_w,
        .cond_ptr = cond_q + begin,
        .a_out = full_a_q + static_cast<size_t>(begin) * 8u,
        .K = static_cast<int32_t>(ql.K),
        .tap_stride_bytes = ql.tap_stride_bytes,
        .shift_z = static_cast<int32_t>(ql.shift_z),
        .frames = frames,
    };
    nam_riscv_a2_full_conv_leaky_slice(&cargs);

    const int16_t *__restrict a_ptr = full_a_q + static_cast<size_t>(begin) * 8u;
    float *__restrict hs_ptr = head_sum + static_cast<size_t>(begin) * 8u;
    const float inv_sz = ql.inv_Sz;
    const int count = frames * 8;
    for (int i = 0; i < count; ++i) {
        hs_ptr[i] += static_cast<float>(a_ptr[i]) * inv_sz;
    }

    if (li + 1 < nam_riscv_detail::kNumLayers) {
        NamRiscvFullResArgs rargs = {
            .a_in = full_a_q + static_cast<size_t>(begin) * 8u,
            .layer_in = full_lin_q + static_cast<size_t>(begin) * 8u,
            .l1x1_w = ql.l1x1_w,
            .l1x1_bias = ql.l1x1_bias,
            .res_scale_q = ql.res_scale_q,
            .shift_1x1 = static_cast<int32_t>(ql.shift_1x1),
            .frames = frames,
        };
        nam_riscv_a2_full_l1x1_residual_slice(&rargs);
    }
}

void nam_riscv_model::run_lite_layer_slice(int li, int begin, int end)
{
    const NamRiscvLayerParams &ql = layers[static_cast<size_t>(li)];
    const int frames = end - begin;
    const int groups8 = frames >> 3;
    const int vec_frames = groups8 << 3;
    const int base = rt.write_pos[li] - rt.active_frames;
    const int K = static_cast<int>(ql.K);
    const int D = static_cast<int>(ql.D);

    if (groups8 > 0) {
        NamRiscvLiteConvArgs cargs = {
            .hist_c0 = ql.hist_p0 + base + begin,
            .hist_c1 = ql.hist_p1 + base + begin,
            .hist_c2 = ql.hist_p2 + base + begin,
            .conv_w = ql.conv_w,
            .conv_bias_rep = ql.conv_bias,
            .mixin_w = ql.mixin_w,
            .cond_ptr = cond_q + begin,
            .a_out_c0 = lite_a_q[0] + begin,
            .a_out_c1 = lite_a_q[1] + begin,
            .a_out_c2 = lite_a_q[2] + begin,
            .K = K,
            .tap_stride_bytes = ql.tap_stride_bytes,
            .shift_z = static_cast<int32_t>(ql.shift_z),
            .groups8 = groups8,
        };
        nam_riscv_a2_lite_conv_leaky_slice(&cargs);
    }

    /* Exact int64 tail for any non-multiple-of-8 frame count. */
    for (int f = begin + vec_frames; f < end; ++f) {
        for (int i_out = 0; i_out < 3; ++i_out) {
            int64_t qacc = ql.conv_bias[i_out * 8] + static_cast<int64_t>(cond_q[f]) * ql.mixin_w[i_out];
            const int16_t *w_ch = ql.conv_w + i_out * (K * 3);
            for (int k = 0; k < K; ++k) {
                const int col = base + f - (K - 1 - k) * D;
                qacc += static_cast<int64_t>(ql.hist_p0[col]) * w_ch[k * 3 + 0];
                qacc += static_cast<int64_t>(ql.hist_p1[col]) * w_ch[k * 3 + 1];
                qacc += static_cast<int64_t>(ql.hist_p2[col]) * w_ch[k * 3 + 2];
            }
            lite_a_q[i_out][f] = nam_riscv_detail::leaky_relu_q16(nam_riscv_detail::sat_i16(qacc >> ql.shift_z));
        }
    }

    const int16_t *__restrict a0 = lite_a_q[0] + begin;
    const int16_t *__restrict a1 = lite_a_q[1] + begin;
    const int16_t *__restrict a2 = lite_a_q[2] + begin;
    float *__restrict hs = head_sum + static_cast<size_t>(begin) * 3u;
    const float inv_sz = ql.inv_Sz;
    for (int i = 0; i < frames; ++i) {
        hs[i * 3 + 0] += static_cast<float>(a0[i]) * inv_sz;
        hs[i * 3 + 1] += static_cast<float>(a1[i]) * inv_sz;
        hs[i * 3 + 2] += static_cast<float>(a2[i]) * inv_sz;
    }

    if (li + 1 < nam_riscv_detail::kNumLayers) {
        if (groups8 > 0) {
            NamRiscvLiteResArgs rargs = {
                .a_in_c0 = lite_a_q[0] + begin,
                .a_in_c1 = lite_a_q[1] + begin,
                .a_in_c2 = lite_a_q[2] + begin,
                .lin_c0 = lite_lin_q[0] + begin,
                .lin_c1 = lite_lin_q[1] + begin,
                .lin_c2 = lite_lin_q[2] + begin,
                .l1x1_w = ql.l1x1_w,
                .l1x1_bias_rep = ql.l1x1_bias,
                .res_scale_q = ql.res_scale_q,
                .shift_1x1 = static_cast<int32_t>(ql.shift_1x1),
                .groups8 = groups8,
            };
            nam_riscv_a2_lite_l1x1_residual_slice(&rargs);
        }

        for (int f = begin + vec_frames; f < end; ++f) {
            const int16_t av0 = lite_a_q[0][f];
            const int16_t av1 = lite_a_q[1][f];
            const int16_t av2 = lite_a_q[2][f];
            for (int c_out = 0; c_out < 3; ++c_out) {
                int64_t qacc =
                    ql.l1x1_bias[c_out * 8] + static_cast<int64_t>(lite_lin_q[c_out][f]) * ql.res_scale_q;
                const int16_t *w_row = ql.l1x1_w + c_out * 3;
                qacc += static_cast<int64_t>(av0) * w_row[0];
                qacc += static_cast<int64_t>(av1) * w_row[1];
                qacc += static_cast<int64_t>(av2) * w_row[2];
                lite_lin_q[c_out][f] = nam_riscv_detail::sat_i16(qacc >> ql.shift_1x1);
            }
        }
    }
}

void nam_riscv_model::run_head_slice(int begin, int end)
{
    const int base = rt.head_write_pos - rt.active_frames;
    if (channels == NAM_RISCV_CHANNELS_FULL) {
        nam_riscv_detail::run_head_slice_fixed<NAM_RISCV_CHANNELS_FULL>(head_w_ch, head_history, head_out, base, head_b,
                                                                        head_scale, begin, end);
    } else {
        nam_riscv_detail::run_head_slice_fixed<NAM_RISCV_CHANNELS_LITE>(head_w_ch, head_history, head_out, base, head_b,
                                                                        head_scale, begin, end);
    }
}

void nam_riscv_model::forward_block(const float *in0, float *out0, int num_frames)
{
    if (num_frames <= 0 || max_buffer_size <= 0 || head_out == nullptr) {
        if (out0 != nullptr && num_frames > 0) {
            std::memset(out0, 0, static_cast<size_t>(num_frames) * sizeof(float));
        }
        return;
    }

    const int cap = max_buffer_size;
    for (int offset = 0; offset < num_frames; offset += cap) {
        const int chunk = std::min(num_frames - offset, cap);
        const float *in_ptr = in0 + offset;
        float *out_ptr = out0 + offset;

        rt.active_frames = chunk;

        int16_t *__restrict cq = cond_q;
        if (channels == NAM_RISCV_CHANNELS_FULL) {
            int16_t *__restrict lq = full_lin_q;
            const float r0 = rechannel_scaled[0];
            const float r1 = rechannel_scaled[1];
            const float r2 = rechannel_scaled[2];
            const float r3 = rechannel_scaled[3];
            const float r4 = rechannel_scaled[4];
            const float r5 = rechannel_scaled[5];
            const float r6 = rechannel_scaled[6];
            const float r7 = rechannel_scaled[7];
            for (int f = 0; f < chunk; ++f) {
                const float x = in_ptr[f];
                cq[f] = nam_riscv_detail::round_f32_to_i16(x * nam_riscv_detail::kCondScale);
                int16_t *dst = lq + static_cast<size_t>(f) * 8u;
                dst[0] = nam_riscv_detail::round_f32_to_i16(x * r0);
                dst[1] = nam_riscv_detail::round_f32_to_i16(x * r1);
                dst[2] = nam_riscv_detail::round_f32_to_i16(x * r2);
                dst[3] = nam_riscv_detail::round_f32_to_i16(x * r3);
                dst[4] = nam_riscv_detail::round_f32_to_i16(x * r4);
                dst[5] = nam_riscv_detail::round_f32_to_i16(x * r5);
                dst[6] = nam_riscv_detail::round_f32_to_i16(x * r6);
                dst[7] = nam_riscv_detail::round_f32_to_i16(x * r7);
            }
        } else {
            int16_t *__restrict l0 = lite_lin_q[0];
            int16_t *__restrict l1 = lite_lin_q[1];
            int16_t *__restrict l2 = lite_lin_q[2];
            const float r0 = rechannel_scaled[0];
            const float r1 = rechannel_scaled[1];
            const float r2 = rechannel_scaled[2];
            for (int f = 0; f < chunk; ++f) {
                const float x = in_ptr[f];
                cq[f] = nam_riscv_detail::round_f32_to_i16(x * nam_riscv_detail::kCondScale);
                l0[f] = nam_riscv_detail::round_f32_to_i16(x * r0);
                l1[f] = nam_riscv_detail::round_f32_to_i16(x * r1);
                l2[f] = nam_riscv_detail::round_f32_to_i16(x * r2);
            }
        }

        std::memset(head_sum, 0, static_cast<size_t>(chunk) * static_cast<size_t>(channels) * sizeof(float));

        const nam_riscv_parallel_runner_fn runner = nam_riscv_detail::g_parallel_runner;
        for (int li = 0; li < nam_riscv_detail::kNumLayers; ++li) {
            ring_write(li, chunk);
            rt.active_layer = li;
            if (runner != nullptr && chunk == 64) {
                runner(&nam_riscv_model::slice_trampoline, this);
            } else {
                slice_trampoline(this, 0, chunk);
            }
        }

        head_ring_write(chunk);
        rt.active_layer = -1;
        if (runner != nullptr && chunk == 64) {
            runner(&nam_riscv_model::slice_trampoline, this);
        } else {
            run_head_slice(0, chunk);
        }

        std::memcpy(out_ptr, head_out, static_cast<size_t>(chunk) * sizeof(float));
    }
}

void nam_riscv_process(nam_riscv_model_t *model, const float *input, float *output, int num_frames)
{
    if (model == nullptr || input == nullptr || output == nullptr || num_frames <= 0) {
        return;
    }
    model->forward_block(input, output, num_frames);
}
