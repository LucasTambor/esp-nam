#include "nam_p4.h"

#include <NAM/wavenet/a2_fast.h>

#include "dsps_dotprod.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>

static const char *TAG = "nam_p4";

extern "C" {

struct NamP4ConvArgs {
    const int16_t *hist_base;
    const int16_t *conv_w;
    const int64_t *conv_bias;
    const int16_t *mixin_w;
    const int16_t *cond_ptr;
    int16_t *a_out;
    int32_t K;
    int32_t tap_stride_bytes;
    int32_t shift_z;
    int32_t frames;
};

struct NamP4ResArgs {
    const int16_t *a_in;
    int16_t *layer_in;
    const int16_t *l1x1_w;
    const int64_t *l1x1_bias;
    int32_t res_scale_q;
    int32_t shift_1x1;
    int32_t frames;
};

void nam_p4_conv_leaky_slice(const NamP4ConvArgs *args);
void nam_p4_l1x1_residual_slice(const NamP4ResArgs *args);

} // extern "C"

namespace
{

using nam::wavenet::a2_fast::kDilations;
using nam::wavenet::a2_fast::kHeadKernelSize;
using nam::wavenet::a2_fast::kKernelSizes;
using nam::wavenet::a2_fast::kLeakySlope;
using nam::wavenet::a2_fast::kNumLayers;

constexpr int kCh = NAM_P4_CHANNELS;
constexpr float kCondScale = 8192.0f;
constexpr float kTargetInt16Peak = 28000.0f;
constexpr int kMaxBlockFrames = 64;

nam_p4_parallel_runner_fn s_parallel_runner = nullptr;

template <typename T>
struct SramBuf {
    T *ptr = nullptr;
    size_t count = 0;

    void alloc(size_t n, const char *name)
    {
        free_buf();
        if (n == 0) {
            return;
        }
        const size_t bytes = n * sizeof(T);
        /* Require MALLOC_CAP_DMA so allocations stay in HP L2MEM (0x4FFxxxxx) and never land in
         * LP RTCRAM (0x50108xxx, inaccessible to 128-bit PIE vector loads), keeping 24 KiB free for SDMMC DMA. */
        constexpr size_t kDmaReserveBytes = 24 * 1024;
        const uint32_t l2mem_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT;
        if (heap_caps_get_free_size(l2mem_caps) >= bytes + kDmaReserveBytes) {
            ptr = static_cast<T *>(heap_caps_aligned_alloc(16, bytes, l2mem_caps));
        }
        if (ptr == nullptr) {
            ptr = static_cast<T *>(heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (ptr != nullptr) {
                ESP_LOGW(TAG, "SPIRAM fallback for %s (%u bytes)", name, static_cast<unsigned>(bytes));
            }
        }
        if (ptr == nullptr) {
            throw std::runtime_error(std::string("nam_p4: allocation failed for ") + name);
        }
        count = n;
        std::memset(ptr, 0, bytes);
    }

    void free_buf()
    {
        if (ptr != nullptr) {
            heap_caps_free(ptr);
            ptr = nullptr;
        }
        count = 0;
    }

    ~SramBuf() { free_buf(); }
    SramBuf() = default;
    SramBuf(const SramBuf &) = delete;
    SramBuf &operator=(const SramBuf &) = delete;
};

static inline int16_t sat_i16(int64_t v)
{
    if (v > 32767) {
        return 32767;
    }
    if (v < -32768) {
        return -32768;
    }
    return static_cast<int16_t>(v);
}

static inline int16_t round_f32_to_i16(float x)
{
    int scaled = 0;
#if defined(__riscv) && defined(__riscv_flen)
    asm volatile("fcvt.w.s %0, %1, rne" : "=r"(scaled) : "f"(x));
#else
    scaled = static_cast<int>(lrintf(x));
#endif
    return sat_i16(scaled);
}

static uint32_t crc32_floats(const float *data, size_t count)
{
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(data);
    const size_t len = count * sizeof(float);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= bytes[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

struct FloatA2Weights {
    float rechannel_w[kCh];
    struct LayerW {
        int K;
        int D;
        int max_lookback;
        std::vector<float> cw; /* [k * 64 + j_in * 8 + i_out] */
        float cb[kCh];
        float mw[kCh];
        float lw[kCh * kCh];   /* [j_in * 8 + i_out] */
        float lb[kCh];
    } layers[kNumLayers];
    float head_w[kHeadKernelSize][kCh];
    float head_b;
    float head_scale;
};

static void unpack_a2_weights(const std::vector<float> &weights, FloatA2Weights *out)
{
    size_t idx = 0;
    auto take = [&]() -> float {
        if (idx >= weights.size()) {
            throw std::runtime_error("nam_p4: weight vector truncated");
        }
        return weights[idx++];
    };

    for (int c = 0; c < kCh; ++c) {
        out->rechannel_w[c] = take();
    }
    for (int li = 0; li < kNumLayers; ++li) {
        auto &L = out->layers[li];
        L.K = kKernelSizes[li];
        L.D = kDilations[li];
        L.max_lookback = (L.K - 1) * L.D;
        L.cw.assign(static_cast<size_t>(L.K) * kCh * kCh, 0.0f);
        for (int i_out = 0; i_out < kCh; ++i_out) {
            for (int j_in = 0; j_in < kCh; ++j_in) {
                for (int k = 0; k < L.K; ++k) {
                    L.cw[static_cast<size_t>(k) * 64 + j_in * 8 + i_out] = take();
                }
            }
        }
        for (int i = 0; i < kCh; ++i) {
            L.cb[i] = take();
        }
        for (int i = 0; i < kCh; ++i) {
            L.mw[i] = take();
        }
        for (int i_out = 0; i_out < kCh; ++i_out) {
            for (int j_in = 0; j_in < kCh; ++j_in) {
                L.lw[j_in * 8 + i_out] = take();
            }
        }
        for (int i = 0; i < kCh; ++i) {
            L.lb[i] = take();
        }
    }
    for (int j_in = 0; j_in < kCh; ++j_in) {
        for (int k = 0; k < kHeadKernelSize; ++k) {
            out->head_w[k][j_in] = take();
        }
    }
    out->head_b = take();
    out->head_scale = take();

    if (idx != weights.size()) {
        throw std::runtime_error("nam_p4: trailing floats in weight stream");
    }
}

class NamP4A2Model final : public nam::DSP
{
public:
    NamP4A2Model(const FloatA2Weights &fw, double expected_sample_rate, const NamP4CalibrationBlob &cal)
        : DSP(1, 1, expected_sample_rate), _cal(cal)
    {
        int prewarm = 1;
        for (int li = 0; li < kNumLayers; ++li) {
            prewarm += fw.layers[li].max_lookback;
        }
        prewarm += kHeadKernelSize - 1;
        _prewarm_samples = prewarm;

        float Sx[kNumLayers];
        float Sz[kNumLayers];
        for (int li = 0; li < kNumLayers; ++li) {
            Sx[li] = kTargetInt16Peak / std::max(cal.mx[li], 1.0e-3f);
            Sz[li] = kTargetInt16Peak / std::max(cal.mz[li], 1.0e-3f);
        }

        /* Forward-bound Sx/Sz so weight quantization multipliers never clip int16 when LeakyReLU shrinks negative z. */
        for (int li = 0; li < kNumLayers; ++li) {
            const auto &fl = fw.layers[li];
            float max_cw = 1.0e-6f;
            float max_mw = 1.0e-6f;
            for (float v : fl.cw) {
                max_cw = std::max(max_cw, std::fabs(v));
            }
            for (int c = 0; c < kCh; ++c) {
                max_mw = std::max(max_mw, std::fabs(fl.mw[c]));
            }
            const double denom_z = std::max(static_cast<double>(max_cw) / Sx[li], static_cast<double>(max_mw) / kCondScale);
            if (Sz[li] * denom_z > 8000.0) {
                Sz[li] = static_cast<float>(8000.0 / denom_z);
            }
            if (li + 1 < kNumLayers) {
                float max_lw = 1.0e-6f;
                for (int i = 0; i < kCh * kCh; ++i) {
                    max_lw = std::max(max_lw, std::fabs(fl.lw[i]));
                }
                const double denom_1 = std::max(static_cast<double>(max_lw) / Sz[li], 1.0 / Sx[li]);
                if (Sx[li + 1] * denom_1 > 8000.0) {
                    Sx[li + 1] = static_cast<float>(8000.0 / denom_1);
                }
            }
        }

        for (int c = 0; c < kCh; ++c) {
            _rechannel_scaled[c] = fw.rechannel_w[c] * Sx[0];
        }

        for (int li = 0; li < kNumLayers; ++li) {
            const auto &fl = fw.layers[li];
            auto &ql = _layers[li];
            ql.K = fl.K;
            ql.D = fl.D;
            ql.max_lookback = fl.max_lookback;
            ql.inv_Sz = 1.0f / Sz[li];

            float max_cw = 1.0e-6f;
            float max_mw = 1.0e-6f;
            for (float v : fl.cw) {
                max_cw = std::max(max_cw, std::fabs(v));
            }
            for (int c = 0; c < kCh; ++c) {
                max_mw = std::max(max_mw, std::fabs(fl.mw[c]));
            }
            const double req_z =
                std::max(static_cast<double>(max_cw) / Sx[li], static_cast<double>(max_mw) / kCondScale) * Sz[li];
            ql.shift_z = std::clamp(static_cast<int>(std::floor(std::log2(32700.0 / req_z))), 1, 30);
            const double mul_z = static_cast<double>(Sz[li]) * static_cast<double>(1ULL << ql.shift_z);

            ql.conv_w.alloc(fl.cw.size(), "p4_conv_w");
            for (size_t i = 0; i < fl.cw.size(); ++i) {
                ql.conv_w.ptr[i] = sat_i16(std::llround(static_cast<double>(fl.cw[i]) * (mul_z / Sx[li])));
            }
            ql.mixin_w.alloc(kCh, "p4_mixin_w");
            ql.conv_bias.alloc(kCh, "p4_conv_bias");
            for (int c = 0; c < kCh; ++c) {
                ql.mixin_w.ptr[c] = sat_i16(std::llround(static_cast<double>(fl.mw[c]) * (mul_z / kCondScale)));
                ql.conv_bias.ptr[c] =
                    std::llround(static_cast<double>(fl.cb[c]) * mul_z) + (1LL << (ql.shift_z - 1));
            }

            if (li + 1 < kNumLayers) {
                float max_lw = 1.0e-6f;
                for (int i = 0; i < kCh * kCh; ++i) {
                    max_lw = std::max(max_lw, std::fabs(fl.lw[i]));
                }
                const double req_1x1 = std::max(static_cast<double>(max_lw) / Sz[li], 1.0 / Sx[li]) * Sx[li + 1];
                ql.shift_1x1 = std::clamp(static_cast<int>(std::floor(std::log2(32700.0 / req_1x1))), 1, 30);
                const double mul_1x1 = static_cast<double>(Sx[li + 1]) * static_cast<double>(1ULL << ql.shift_1x1);

                ql.res_scale_q = sat_i16(std::llround(mul_1x1 / Sx[li]));
                ql.l1x1_w.alloc(kCh * kCh, "p4_l1x1_w");
                for (int i = 0; i < kCh * kCh; ++i) {
                    ql.l1x1_w.ptr[i] = sat_i16(std::llround(static_cast<double>(fl.lw[i]) * (mul_1x1 / Sz[li])));
                }
                ql.l1x1_bias.alloc(kCh, "p4_l1x1_bias");
                for (int c = 0; c < kCh; ++c) {
                    ql.l1x1_bias.ptr[c] =
                        std::llround(static_cast<double>(fl.lb[c]) * mul_1x1) + (1LL << (ql.shift_1x1 - 1));
                }
            }
        }

        _head_w_packed.fill(0.0f);
        for (int k = 0; k < kHeadKernelSize; ++k) {
            for (int c = 0; c < kCh; ++c) {
                _head_w_packed[static_cast<size_t>(k) * kCh + c] = fw.head_w[k][c];
            }
        }
        _head_b = fw.head_b;
        _head_scale = fw.head_scale;

        SetMaxBufferSize(kMaxBlockFrames);
        _apply_cached_prewarm();
    }

    int GetPrewarmSamples() override { return _prewarm_samples; }

    void prewarm() override
    {
        /* Prewarm steady-state is already captured during calibration / .p4cache restore. */
        _apply_cached_prewarm();
    }

    void evaluate_calibration_block(const float *in64, float *out64)
    {
        const float *in_ptr = in64;
        float *out_ptr = out64;
        process(const_cast<float **>(&in_ptr), &out_ptr, kMaxBlockFrames);
    }

    IRAM_ATTR void process(NAM_SAMPLE **input, NAM_SAMPLE **output, int num_frames) override
    {
        if (num_frames <= 0) {
            return;
        }
        if (num_frames > GetMaxBufferSize()) {
            SetMaxBufferSize(num_frames);
            _apply_cached_prewarm();
        }
        _active_frames = num_frames;

        const float *__restrict in0 = input[0];
        float *__restrict out0 = output[0];
        int16_t *__restrict cond_q = _cond_q.ptr;
        int16_t *__restrict lin_q = _layer_in_q.ptr;

        for (int f = 0; f < num_frames; ++f) {
            const float x = in0[f];
            cond_q[f] = round_f32_to_i16(x * kCondScale);
            int16_t *dst = lin_q + static_cast<size_t>(f) * kCh;
            for (int c = 0; c < kCh; ++c) {
                dst[c] = round_f32_to_i16(x * _rechannel_scaled[c]);
            }
        }

        std::memset(_head_sum.ptr, 0, static_cast<size_t>(num_frames) * kCh * sizeof(float));

        nam_p4_parallel_runner_fn runner = s_parallel_runner;
        for (int li = 0; li < kNumLayers; ++li) {
            _ring_write(_layers[li], num_frames);
            _active_layer = li;
            if (runner != nullptr && num_frames == 64) {
                runner(&NamP4A2Model::_slice_trampoline, this);
            } else {
                _run_layer_slice(li, 0, num_frames);
            }
        }

        _head_ring_write(num_frames);
        _active_layer = -1;
        if (runner != nullptr && num_frames == 64) {
            runner(&NamP4A2Model::_slice_trampoline, this);
        } else {
            _run_head_slice(0, num_frames);
        }

        std::memcpy(out0, _head_out.ptr, static_cast<size_t>(num_frames) * sizeof(float));
    }

protected:
    void SetMaxBufferSize(int maxBufferSize) override
    {
        const int mbs = std::max(maxBufferSize, kMaxBlockFrames);
        if (mbs == GetMaxBufferSize() && _head_out.ptr != nullptr) {
            return;
        }
        DSP::SetMaxBufferSize(mbs);

        _cond_q.alloc(static_cast<size_t>(mbs) + 8, "p4_cond_q");
        _layer_in_q.alloc(static_cast<size_t>(mbs) * kCh, "p4_layer_in_q");
        _a_scratch_q.alloc(static_cast<size_t>(mbs) * kCh, "p4_a_scratch_q");
        _head_sum.alloc(static_cast<size_t>(mbs) * kCh, "p4_head_sum");
        _head_out.alloc(static_cast<size_t>(mbs), "p4_head_out");

        for (auto &ql : _layers) {
            ql.history_cols = ql.max_lookback + mbs;
            ql.history.alloc(static_cast<size_t>(ql.history_cols) * kCh, "p4_hist");
            ql.write_pos = ql.max_lookback;
        }

        const int head_look = kHeadKernelSize - 1;
        _head_history_cols = head_look + mbs;
        /* +4 floats tail guard for dsps_dotprod_f32_arp4 software-pipelined prefetch. */
        _head_history.alloc(static_cast<size_t>(_head_history_cols) * kCh + 4, "p4_head_hist");
        _head_write_pos = head_look;
    }

private:
    struct QuantLayer {
        int K = 0;
        int D = 0;
        int max_lookback = 0;
        int shift_z = 15;
        int shift_1x1 = 15;
        int16_t res_scale_q = 0;
        float inv_Sz = 1.0f;

        SramBuf<int16_t> conv_w;
        SramBuf<int16_t> mixin_w;
        SramBuf<int64_t> conv_bias;
        SramBuf<int16_t> l1x1_w;
        SramBuf<int64_t> l1x1_bias;

        SramBuf<int16_t> history;
        int history_cols = 0;
        int write_pos = 0;
    };

    NamP4CalibrationBlob _cal{};
    float _rechannel_scaled[kCh]{};
    std::array<QuantLayer, kNumLayers> _layers{};

    alignas(16) std::array<float, static_cast<size_t>(kHeadKernelSize) * kCh + 4> _head_w_packed{};
    float _head_b = 0.0f;
    float _head_scale = 1.0f;

    SramBuf<float> _head_history;
    int _head_history_cols = 0;
    int _head_write_pos = 0;

    SramBuf<int16_t> _cond_q;
    SramBuf<int16_t> _layer_in_q;
    SramBuf<int16_t> _a_scratch_q;
    SramBuf<float> _head_sum;
    SramBuf<float> _head_out;

    int _prewarm_samples = 0;
    int _active_frames = 0;
    int _active_layer = -1;

    void _apply_cached_prewarm()
    {
        for (int li = 0; li < kNumLayers; ++li) {
            auto &ql = _layers[li];
            for (int col = 0; col < ql.history_cols; ++col) {
                std::memcpy(ql.history.ptr + static_cast<size_t>(col) * kCh, _cal.prewarm_hist[li],
                            kCh * sizeof(int16_t));
            }
            ql.write_pos = ql.max_lookback;
        }
        for (int col = 0; col < _head_history_cols; ++col) {
            std::memcpy(_head_history.ptr + static_cast<size_t>(col) * kCh, _cal.prewarm_head, kCh * sizeof(float));
        }
        _head_write_pos = kHeadKernelSize - 1;
    }

    IRAM_ATTR void _ring_write(QuantLayer &ql, int num_frames)
    {
        if (ql.write_pos + num_frames > ql.history_cols) {
            const int keep = ql.max_lookback;
            std::memmove(ql.history.ptr, ql.history.ptr + static_cast<size_t>(ql.write_pos - keep) * kCh,
                         static_cast<size_t>(keep) * kCh * sizeof(int16_t));
            ql.write_pos = keep;
        }
        std::memcpy(ql.history.ptr + static_cast<size_t>(ql.write_pos) * kCh, _layer_in_q.ptr,
                    static_cast<size_t>(num_frames) * kCh * sizeof(int16_t));
        ql.write_pos += num_frames;
    }

    IRAM_ATTR void _head_ring_write(int num_frames)
    {
        const int keep = kHeadKernelSize - 1;
        if (_head_write_pos + num_frames > _head_history_cols) {
            std::memmove(_head_history.ptr, _head_history.ptr + static_cast<size_t>(_head_write_pos - keep) * kCh,
                         static_cast<size_t>(keep) * kCh * sizeof(float));
            _head_write_pos = keep;
        }
        std::memcpy(_head_history.ptr + static_cast<size_t>(_head_write_pos) * kCh, _head_sum.ptr,
                    static_cast<size_t>(num_frames) * kCh * sizeof(float));
        _head_write_pos += num_frames;
    }

    IRAM_ATTR static void _slice_trampoline(void *ctx, int begin, int end)
    {
        auto *self = static_cast<NamP4A2Model *>(ctx);
        const int li = self->_active_layer;
        if (li >= 0) {
            self->_run_layer_slice(li, begin, end);
        } else {
            self->_run_head_slice(begin, end);
        }
    }

    IRAM_ATTR void _run_layer_slice(int li, int begin, int end)
    {
        const QuantLayer &ql = _layers[li];
        const int frames = end - begin;
        const int base = ql.write_pos - _active_frames;

        NamP4ConvArgs cargs = {
            .hist_base = ql.history.ptr + static_cast<size_t>(base + begin) * kCh,
            .conv_w = ql.conv_w.ptr,
            .conv_bias = ql.conv_bias.ptr,
            .mixin_w = ql.mixin_w.ptr,
            .cond_ptr = _cond_q.ptr + begin,
            .a_out = _a_scratch_q.ptr + static_cast<size_t>(begin) * kCh,
            .K = ql.K,
            .tap_stride_bytes = ql.D * (kCh * static_cast<int32_t>(sizeof(int16_t))),
            .shift_z = ql.shift_z,
            .frames = frames,
        };
        nam_p4_conv_leaky_slice(&cargs);

        const int16_t *__restrict a_ptr = _a_scratch_q.ptr + static_cast<size_t>(begin) * kCh;
        float *__restrict hs_ptr = _head_sum.ptr + static_cast<size_t>(begin) * kCh;
        const float inv_sz = ql.inv_Sz;
        const int count = frames * kCh;
        for (int i = 0; i < count; ++i) {
            hs_ptr[i] += static_cast<float>(a_ptr[i]) * inv_sz;
        }

        if (li + 1 < kNumLayers) {
            NamP4ResArgs rargs = {
                .a_in = _a_scratch_q.ptr + static_cast<size_t>(begin) * kCh,
                .layer_in = _layer_in_q.ptr + static_cast<size_t>(begin) * kCh,
                .l1x1_w = ql.l1x1_w.ptr,
                .l1x1_bias = ql.l1x1_bias.ptr,
                .res_scale_q = ql.res_scale_q,
                .shift_1x1 = ql.shift_1x1,
                .frames = frames,
            };
            nam_p4_l1x1_residual_slice(&rargs);
        }
    }

    IRAM_ATTR void _run_head_slice(int begin, int end)
    {
        const int base = _head_write_pos - _active_frames;
        constexpr int dot_len = kHeadKernelSize * kCh;
        const float *__restrict w_packed = _head_w_packed.data();
        const float *__restrict h_hist = _head_history.ptr;
        float *__restrict out = _head_out.ptr;
        const float hb = _head_b;
        const float hscale = _head_scale;

        for (int f = begin; f < end; ++f) {
            const float *window = h_hist + static_cast<size_t>(base + f - (kHeadKernelSize - 1)) * kCh;
            float dot = 0.0f;
            (void)dsps_dotprod_f32(w_packed, window, &dot, dot_len);
            out[f] = (hb + dot) * hscale;
        }
    }
};

static void calibrate_a2_full(const FloatA2Weights &fw, uint32_t crc, NamP4CalibrationBlob *cal,
                              std::vector<float> *out_val_sig, std::vector<float> *out_val_ref,
                              nam_p4_yield_fn yield_fn, nam_p4_progress_fn progress_fn)
{
    std::memset(cal, 0, sizeof(*cal));
    cal->magic = NAM_P4_CACHE_MAGIC;
    cal->version = NAM_P4_CACHE_VERSION;
    cal->weights_crc32 = crc;

    /* 6400 silence prewarm frames (> 6347 receptive field) + 1536 multi-tone sweep frames (0.04..1.50). */
    constexpr int kPreFrames = 6400;
    constexpr int kSweepFrames = 1536;
    constexpr int kTotalFrames = kPreFrames + kSweepFrames;

    std::vector<float> sig(kTotalFrames, 0.0f);
    for (int n = 0; n < kSweepFrames; ++n) {
        const float t = static_cast<float>(n) / 48000.0f;
        const float env = 0.04f + 1.46f * (static_cast<float>(n) / static_cast<float>(kSweepFrames));
        sig[kPreFrames + n] = env * (0.58f * std::sin(2.0f * 3.14159265f * 110.0f * t) +
                                     0.27f * std::sin(2.0f * 3.14159265f * 277.18f * t) +
                                     0.18f * std::sin(2.0f * 3.14159265f * 440.0f * t));
    }

    std::vector<float> lin(static_cast<size_t>(kTotalFrames) * kCh, 0.0f);
    std::vector<float> hsum(static_cast<size_t>(kTotalFrames) * kCh, 0.0f);
    std::vector<float> z_buf(static_cast<size_t>(kTotalFrames) * kCh, 0.0f);

    for (int n = 0; n < kTotalFrames; ++n) {
        for (int c = 0; c < kCh; ++c) {
            lin[static_cast<size_t>(n) * kCh + c] = sig[n] * fw.rechannel_w[c];
        }
    }

    float steady_x[kNumLayers][kCh]{};

    for (int li = 0; li < kNumLayers; ++li) {
        if (progress_fn != nullptr && (li % 4) == 0) {
            progress_fn(10 + (li * 60) / kNumLayers, "Calibrating A2-Full scales");
        }
        const auto &L = fw.layers[li];

        float max_x = 1.0e-3f;
        for (float v : lin) {
            max_x = std::max(max_x, std::fabs(v));
        }
        cal->mx[li] = max_x * 1.55f;
        std::memcpy(steady_x[li], &lin[static_cast<size_t>(kPreFrames - 1) * kCh], kCh * sizeof(float));

        float max_z = 1.0e-3f;
        for (int n = 0; n < kTotalFrames; ++n) {
            float acc[kCh];
            for (int i = 0; i < kCh; ++i) {
                acc[i] = L.cb[i] + sig[n] * L.mw[i];
            }
            for (int k = 0; k < L.K; ++k) {
                const int src_n = n - (L.K - 1 - k) * L.D;
                if (src_n < 0) {
                    continue;
                }
                const float *x = &lin[static_cast<size_t>(src_n) * kCh];
                const float *wk = &L.cw[static_cast<size_t>(k) * 64];
                for (int j_in = 0; j_in < kCh; ++j_in) {
                    const float xj = x[j_in];
                    const float *row = wk + j_in * 8;
                    for (int i = 0; i < kCh; ++i) {
                        acc[i] += xj * row[i];
                    }
                }
            }
            float * z_dst = &z_buf[static_cast<size_t>(n) * kCh];
            float * hs_dst = &hsum[static_cast<size_t>(n) * kCh];
            for (int i = 0; i < kCh; ++i) {
                max_z = std::max(max_z, std::fabs(acc[i]));
                const float a = (acc[i] >= 0.0f) ? acc[i] : (acc[i] * kLeakySlope);
                z_dst[i] = a;
                hs_dst[i] += a;
            }
        }
        cal->mz[li] = max_z * 1.55f;

        if (li + 1 < kNumLayers) {
            for (int n = 0; n < kTotalFrames; ++n) {
                const float *a = &z_buf[static_cast<size_t>(n) * kCh];
                float *x_io = &lin[static_cast<size_t>(n) * kCh];
                float nx[kCh];
                for (int i = 0; i < kCh; ++i) {
                    nx[i] = x_io[i] + L.lb[i];
                }
                for (int j_in = 0; j_in < kCh; ++j_in) {
                    const float aj = a[j_in];
                    const float *row = &L.lw[j_in * 8];
                    for (int i = 0; i < kCh; ++i) {
                        nx[i] += aj * row[i];
                    }
                }
                std::memcpy(x_io, nx, sizeof(nx));
            }
        }

        if (yield_fn != nullptr) {
            yield_fn();
        }
    }

    /* Forward-bound mx/mz so weight quantization multipliers never clip int16 when LeakyReLU shrinks negative z. */
    float Sx_cal[kNumLayers];
    float Sz_cal[kNumLayers];
    for (int li = 0; li < kNumLayers; ++li) {
        Sx_cal[li] = kTargetInt16Peak / std::max(cal->mx[li], 1.0e-3f);
        Sz_cal[li] = kTargetInt16Peak / std::max(cal->mz[li], 1.0e-3f);
    }
    for (int li = 0; li < kNumLayers; ++li) {
        const auto &fl = fw.layers[li];
        float max_cw = 1.0e-6f;
        float max_mw = 1.0e-6f;
        for (float v : fl.cw) {
            max_cw = std::max(max_cw, std::fabs(v));
        }
        for (int c = 0; c < kCh; ++c) {
            max_mw = std::max(max_mw, std::fabs(fl.mw[c]));
        }
        const double denom_z =
            std::max(static_cast<double>(max_cw) / Sx_cal[li], static_cast<double>(max_mw) / kCondScale);
        if (Sz_cal[li] * denom_z > 8000.0) {
            Sz_cal[li] = static_cast<float>(8000.0 / denom_z);
            cal->mz[li] = kTargetInt16Peak / Sz_cal[li];
        }
        if (li + 1 < kNumLayers) {
            float max_lw = 1.0e-6f;
            for (int i = 0; i < kCh * kCh; ++i) {
                max_lw = std::max(max_lw, std::fabs(fl.lw[i]));
            }
            const double denom_1 = std::max(static_cast<double>(max_lw) / Sz_cal[li], 1.0 / Sx_cal[li]);
            if (Sx_cal[li + 1] * denom_1 > 8000.0) {
                Sx_cal[li + 1] = static_cast<float>(8000.0 / denom_1);
                cal->mx[li + 1] = kTargetInt16Peak / Sx_cal[li + 1];
            }
        }
    }

    /* Quantize steady-state prewarm history at each layer's bounded Sx[li]. */
    for (int li = 0; li < kNumLayers; ++li) {
        for (int c = 0; c < kCh; ++c) {
            cal->prewarm_hist[li][c] = round_f32_to_i16(steady_x[li][c] * Sx_cal[li]);
        }
    }
    std::memcpy(cal->prewarm_head, &hsum[static_cast<size_t>(kPreFrames - 1) * kCh], kCh * sizeof(float));

    /* Compute float reference output on the 1536-frame sweep (after prewarm) for RMS verification. */
    out_val_sig->assign(sig.begin() + kPreFrames, sig.end());
    out_val_ref->resize(kSweepFrames);
    for (int n = 0; n < kSweepFrames; ++n) {
        const int idx_n = kPreFrames + n;
        float y = fw.head_b;
        for (int k = 0; k < kHeadKernelSize; ++k) {
            const int src_n = idx_n - (kHeadKernelSize - 1 - k);
            const float *hs = &hsum[static_cast<size_t>(src_n) * kCh];
            for (int c = 0; c < kCh; ++c) {
                y += hs[c] * fw.head_w[k][c];
            }
        }
        (*out_val_ref)[n] = y * fw.head_scale;
    }
}

} // namespace

void nam_p4_set_parallel_runner(nam_p4_parallel_runner_fn runner)
{
    s_parallel_runner = runner;
}

bool nam_p4_self_test(int *out_max_lsb_diff)
{
    constexpr int kK = 15;
    constexpr int kD = 3;
    constexpr int kLook = (kK - 1) * kD;
    constexpr int kFrames = 16;
    constexpr int kHistCols = kLook + kFrames;
    constexpr int kShiftZ = 18;
    constexpr int kShift1x1 = 19;

    alignas(16) int16_t hist[kHistCols * kCh];
    alignas(16) int16_t conv_w[kK * 64];
    alignas(16) int64_t conv_bias[kCh];
    alignas(16) int16_t mixin_w[kCh];
    alignas(16) int16_t cond_q[kFrames];
    alignas(16) int16_t a_asm[kFrames * kCh]{};
    alignas(16) int16_t a_ref[kFrames * kCh]{};
    alignas(16) int16_t lin_asm[kFrames * kCh];
    alignas(16) int16_t lin_ref[kFrames * kCh];
    alignas(16) int16_t l1x1_w[64];
    alignas(16) int64_t l1x1_bias[kCh];

    uint32_t rng = 0x5A17C3E9u;
    auto next_i16 = [&](int mod) -> int16_t {
        rng = rng * 1664525u + 1013904223u;
        return static_cast<int16_t>(static_cast<int32_t>((rng >> 16) % static_cast<uint32_t>(2 * mod + 1)) - mod);
    };

    for (int i = 0; i < kHistCols * kCh; ++i) {
        hist[i] = next_i16(12000);
    }
    for (int i = 0; i < kK * 64; ++i) {
        conv_w[i] = next_i16(6000);
    }
    for (int c = 0; c < kCh; ++c) {
        conv_bias[c] = static_cast<int64_t>(next_i16(4000)) * (1LL << kShiftZ) + (1LL << (kShiftZ - 1));
        mixin_w[c] = next_i16(6000);
        l1x1_bias[c] = static_cast<int64_t>(next_i16(3000)) * (1LL << kShift1x1) + (1LL << (kShift1x1 - 1));
    }
    for (int f = 0; f < kFrames; ++f) {
        cond_q[f] = next_i16(8192);
    }
    for (int i = 0; i < 64; ++i) {
        l1x1_w[i] = next_i16(7000);
    }
    for (int i = 0; i < kFrames * kCh; ++i) {
        lin_asm[i] = lin_ref[i] = next_i16(10000);
    }

    NamP4ConvArgs cargs = {
        .hist_base = hist + kLook * kCh,
        .conv_w = conv_w,
        .conv_bias = conv_bias,
        .mixin_w = mixin_w,
        .cond_ptr = cond_q,
        .a_out = a_asm,
        .K = kK,
        .tap_stride_bytes = kD * (kCh * static_cast<int32_t>(sizeof(int16_t))),
        .shift_z = kShiftZ,
        .frames = kFrames,
    };
    nam_p4_conv_leaky_slice(&cargs);

    for (int f = 0; f < kFrames; ++f) {
        int64_t qacc[kCh];
        for (int i = 0; i < kCh; ++i) {
            qacc[i] = conv_bias[i] + static_cast<int64_t>(cond_q[f]) * mixin_w[i];
        }
        for (int k = 0; k < kK; ++k) {
            const int col = kLook + f - (kK - 1 - k) * kD;
            const int16_t *x = hist + col * kCh;
            const int16_t *wk = conv_w + k * 64;
            for (int j_in = 0; j_in < kCh; ++j_in) {
                for (int i = 0; i < kCh; ++i) {
                    qacc[i] += static_cast<int64_t>(x[j_in]) * wk[j_in * 8 + i];
                }
            }
        }
        for (int i = 0; i < kCh; ++i) {
            const int16_t zq = sat_i16(qacc[i] >> kShiftZ);
            const int16_t pos = std::max<int16_t>(zq, 0);
            const int16_t neg = std::min<int16_t>(zq, 0);
            const int16_t neg_s = static_cast<int16_t>((static_cast<int32_t>(neg) * 2621) >> 18);
            a_ref[f * kCh + i] = sat_i16(static_cast<int32_t>(pos) + neg_s);
        }
    }

    const int16_t res_scale_q = 14500;
    NamP4ResArgs rargs = {
        .a_in = a_asm,
        .layer_in = lin_asm,
        .l1x1_w = l1x1_w,
        .l1x1_bias = l1x1_bias,
        .res_scale_q = res_scale_q,
        .shift_1x1 = kShift1x1,
        .frames = kFrames,
    };
    nam_p4_l1x1_residual_slice(&rargs);

    for (int f = 0; f < kFrames; ++f) {
        int64_t qacc2[kCh];
        for (int i = 0; i < kCh; ++i) {
            qacc2[i] = l1x1_bias[i] + static_cast<int64_t>(lin_ref[f * kCh + i]) * res_scale_q;
        }
        const int16_t *aq = a_ref + f * kCh;
        for (int j_in = 0; j_in < kCh; ++j_in) {
            for (int i = 0; i < kCh; ++i) {
                qacc2[i] += static_cast<int64_t>(aq[j_in]) * l1x1_w[j_in * 8 + i];
            }
        }
        for (int i = 0; i < kCh; ++i) {
            lin_ref[f * kCh + i] = sat_i16(qacc2[i] >> kShift1x1);
        }
    }

    int max_diff = 0;
    for (int i = 0; i < kFrames * kCh; ++i) {
        max_diff = std::max(max_diff, std::abs(static_cast<int>(a_asm[i]) - static_cast<int>(a_ref[i])));
        max_diff = std::max(max_diff, std::abs(static_cast<int>(lin_asm[i]) - static_cast<int>(lin_ref[i])));
    }
    if (out_max_lsb_diff != nullptr) {
        *out_max_lsb_diff = max_diff;
    }
    return max_diff <= 1;
}

std::unique_ptr<nam::DSP> nam_p4_create_a2_full(std::vector<float> weights, double expected_sample_rate,
                                                const NamP4CalibrationBlob *cached_cal, NamP4CalibrationBlob *out_cal,
                                                nam_p4_yield_fn yield_fn, nam_p4_progress_fn progress_fn)
{
    const uint32_t crc = crc32_floats(weights.data(), weights.size());
    FloatA2Weights fw;
    unpack_a2_weights(weights, &fw);

    /* Free input vector before allocating SRAM buffers. */
    std::vector<float>().swap(weights);

    NamP4CalibrationBlob cal{};
    if (cached_cal != nullptr && cached_cal->magic == NAM_P4_CACHE_MAGIC &&
        cached_cal->version == NAM_P4_CACHE_VERSION && cached_cal->weights_crc32 == crc) {
        cal = *cached_cal;
        if (out_cal != nullptr) {
            *out_cal = cal;
        }
        return std::make_unique<NamP4A2Model>(fw, expected_sample_rate, cal);
    }

    std::vector<float> val_sig;
    std::vector<float> val_ref;
    calibrate_a2_full(fw, crc, &cal, &val_sig, &val_ref, yield_fn, progress_fn);

    if (progress_fn != nullptr) {
        progress_fn(80, "Verifying PIE Xesppie accuracy");
    }

    auto model = std::make_unique<NamP4A2Model>(fw, expected_sample_rate, cal);

    /* Measure actual silicon PIE vs IEEE float32 RMS error across all 1536 sweep frames (24 x 64-frame blocks). */
    double err_sq = 0.0;
    const size_t n_frames = val_sig.size();
    alignas(16) float in_blk[kMaxBlockFrames]{};
    alignas(16) float out_blk[kMaxBlockFrames]{};
    for (size_t off = 0; off + kMaxBlockFrames <= n_frames; off += kMaxBlockFrames) {
        std::memcpy(in_blk, val_sig.data() + off, kMaxBlockFrames * sizeof(float));
        model->evaluate_calibration_block(in_blk, out_blk);
        for (int i = 0; i < kMaxBlockFrames; ++i) {
            const double d = static_cast<double>(out_blk[i]) - static_cast<double>(val_ref[off + i]);
            err_sq += d * d;
        }
        if (yield_fn != nullptr) {
            yield_fn();
        }
    }
    cal.rms_error = static_cast<float>(std::sqrt(err_sq / static_cast<double>(n_frames)));

    /* Reset prewarm state cleanly after validation sweep so live audio starts from silence steady-state. */
    model->prewarm();

    if (out_cal != nullptr) {
        *out_cal = cal;
    }
    return model;
}
