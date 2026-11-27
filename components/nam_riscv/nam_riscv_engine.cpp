#include "nam_riscv.h"
#include "nam_riscv_internal.h"

#include "dsps_dotprod.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <strings.h>
#include <vector>

static const char *TAG = "nam_riscv";

extern "C" {

struct NamRiscvFullConvArgs {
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

struct NamRiscvFullResArgs {
    const int16_t *a_in;
    int16_t *layer_in;
    const int16_t *l1x1_w;
    const int64_t *l1x1_bias;
    int32_t res_scale_q;
    int32_t shift_1x1;
    int32_t frames;
};

struct NamRiscvLiteConvArgs {
    const int16_t *hist_c0;
    const int16_t *hist_c1;
    const int16_t *hist_c2;
    const int16_t *conv_w;
    const int64_t *conv_bias_rep;
    const int16_t *mixin_w;
    const int16_t *cond_ptr;
    int16_t *a_out_c0;
    int16_t *a_out_c1;
    int16_t *a_out_c2;
    int32_t K;
    int32_t tap_stride_bytes;
    int32_t shift_z;
    int32_t groups8;
};

struct NamRiscvLiteResArgs {
    const int16_t *a_in_c0;
    const int16_t *a_in_c1;
    const int16_t *a_in_c2;
    int16_t *lin_c0;
    int16_t *lin_c1;
    int16_t *lin_c2;
    const int16_t *l1x1_w;
    const int64_t *l1x1_bias_rep;
    int32_t res_scale_q;
    int32_t shift_1x1;
    int32_t groups8;
};

void nam_riscv_a2_full_conv_leaky_slice(const NamRiscvFullConvArgs *args);
void nam_riscv_a2_full_l1x1_residual_slice(const NamRiscvFullResArgs *args);
void nam_riscv_a2_lite_conv_leaky_slice(const NamRiscvLiteConvArgs *args);
void nam_riscv_a2_lite_l1x1_residual_slice(const NamRiscvLiteResArgs *args);

} // extern "C"

namespace {

using nam_riscv_detail::kDilations;
using nam_riscv_detail::kHeadKernelSize;
using nam_riscv_detail::kKernelSizes;
using nam_riscv_detail::kLeakySlope;
using nam_riscv_detail::kNumLayers;
using nam_riscv_detail::write_err;

constexpr float kCondScale = 8192.0f;
constexpr float kTargetInt16Peak = 28000.0f;
constexpr int kMaxBlockFrames = 64;
constexpr size_t kDmaReserveBytes = 24 * 1024;

nam_riscv_parallel_runner_fn s_parallel_runner = nullptr;

template <typename T>
struct SramBuf {
    T *ptr = nullptr;
    size_t count = 0;

    bool alloc(size_t n, const char *name)
    {
        free_buf();
        if (n == 0) {
            return true;
        }
        const size_t bytes = ((n * sizeof(T)) + 15u) & ~static_cast<size_t>(15u);
        /* Require MALLOC_CAP_DMA so allocations stay in HP L2MEM (0x4FFxxxxx) and never land in
         * LP RTCRAM/SPM (inaccessible to 128-bit PIE vector loads), preserving 24 KiB for SDMMC DMA. */
        const uint32_t l2mem_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT;
        if (heap_caps_get_free_size(l2mem_caps) >= bytes + kDmaReserveBytes) {
            ptr = static_cast<T *>(heap_caps_aligned_alloc(16, bytes, l2mem_caps));
        }
        if (ptr == nullptr) {
#if CONFIG_SPIRAM
            ptr = static_cast<T *>(heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (ptr != nullptr) {
                ESP_LOGW(TAG, "SPIRAM fallback for %s (%u bytes)", name, static_cast<unsigned>(bytes));
            }
#else
            ptr = static_cast<T *>(heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_8BIT));
#endif
        }
        if (ptr == nullptr) {
            ESP_LOGE(TAG, "allocation failed for %s (%u bytes)", name, static_cast<unsigned>(bytes));
            return false;
        }
        count = n;
        std::memset(ptr, 0, bytes);
        return true;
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

struct RawFileBuf {
    uint8_t *data = nullptr;
    size_t size = 0;

    ~RawFileBuf()
    {
        if (data != nullptr) {
            heap_caps_free(data);
        }
    }
};

static bool load_raw_file(const char *path, RawFileBuf *out, char *err_buf, size_t err_len)
{
    FILE *fp = std::fopen(path, "rb");
    if (fp == nullptr) {
        write_err(err_buf, err_len, "Cannot open file");
        return false;
    }
    if (std::fseek(fp, 0, SEEK_END) != 0) {
        std::fclose(fp);
        write_err(err_buf, err_len, "File seek failed");
        return false;
    }
    const long fsz = std::ftell(fp);
    if (fsz <= 0) {
        std::fclose(fp);
        write_err(err_buf, err_len, "File is empty");
        return false;
    }
    std::rewind(fp);

    const size_t nbytes = static_cast<size_t>(fsz);
    uint8_t *buf = nullptr;
#if CONFIG_SPIRAM
    buf = static_cast<uint8_t *>(heap_caps_malloc(nbytes + 1u, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
#endif
    if (buf == nullptr) {
        buf = static_cast<uint8_t *>(heap_caps_malloc(nbytes + 1u, MALLOC_CAP_8BIT));
    }
    if (buf == nullptr) {
        std::fclose(fp);
        write_err(err_buf, err_len, "Out of memory reading model file");
        return false;
    }

    const size_t rd = std::fread(buf, 1, nbytes, fp);
    std::fclose(fp);
    if (rd != nbytes) {
        heap_caps_free(buf);
        write_err(err_buf, err_len, "File read truncated");
        return false;
    }
    buf[nbytes] = 0;
    out->data = buf;
    out->size = nbytes;
    return true;
}

static bool has_namb_extension(const char *path)
{
    const char *dot = std::strrchr(path, '.');
    return dot != nullptr && strcasecmp(dot, ".namb") == 0;
}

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

static inline int16_t leaky_relu_q16(int16_t zq)
{
    const int16_t pos = std::max<int16_t>(zq, 0);
    const int16_t neg = std::min<int16_t>(zq, 0);
    const int16_t neg_s = static_cast<int16_t>((static_cast<int32_t>(neg) * 2621) >> 18);
    return sat_i16(static_cast<int32_t>(pos) + neg_s);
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
    int C = 0;
    float rechannel_w[NAM_RISCV_CHANNELS_FULL]{};
    struct LayerW {
        int K = 0;
        int D = 0;
        int max_lookback = 0;
        std::vector<float> cw; /* [k * C * C + j_in * C + i_out] */
        float cb[NAM_RISCV_CHANNELS_FULL]{};
        float mw[NAM_RISCV_CHANNELS_FULL]{};
        float lw[NAM_RISCV_CHANNELS_FULL * NAM_RISCV_CHANNELS_FULL]{}; /* [j_in * C + i_out] */
        float lb[NAM_RISCV_CHANNELS_FULL]{};
    } layers[kNumLayers];
    float head_w[kHeadKernelSize][NAM_RISCV_CHANNELS_FULL]{};
    float head_b = 0.0f;
    float head_scale = 1.0f;
};

static bool unpack_a2_weights(const float *weights, size_t weight_count, int C, FloatA2Weights *out, char *err_buf,
                              size_t err_len)
{
    if (C != NAM_RISCV_CHANNELS_LITE && C != NAM_RISCV_CHANNELS_FULL) {
        write_err(err_buf, err_len, "Unsupported A2 channel count %d (expected 3 or 8)", C);
        return false;
    }
    const uint32_t expected = nam_riscv_detail::expected_a2_weight_count(C);
    if (weight_count != expected) {
        write_err(err_buf, err_len, "Weight count %u != expected %u for %dch A2", static_cast<unsigned>(weight_count),
                  static_cast<unsigned>(expected), C);
        return false;
    }

    out->C = C;
    size_t idx = 0;
    auto take = [&]() -> float { return weights[idx++]; };

    for (int c = 0; c < C; ++c) {
        out->rechannel_w[c] = take();
    }
    for (int li = 0; li < kNumLayers; ++li) {
        auto &L = out->layers[li];
        L.K = kKernelSizes[li];
        L.D = kDilations[li];
        L.max_lookback = (L.K - 1) * L.D;
        L.cw.assign(static_cast<size_t>(L.K) * C * C, 0.0f);
        for (int i_out = 0; i_out < C; ++i_out) {
            for (int j_in = 0; j_in < C; ++j_in) {
                for (int k = 0; k < L.K; ++k) {
                    L.cw[static_cast<size_t>(k) * C * C + j_in * C + i_out] = take();
                }
            }
        }
        for (int i = 0; i < C; ++i) {
            L.cb[i] = take();
        }
        for (int i = 0; i < C; ++i) {
            L.mw[i] = take();
        }
        for (int i_out = 0; i_out < C; ++i_out) {
            for (int j_in = 0; j_in < C; ++j_in) {
                L.lw[j_in * C + i_out] = take();
            }
        }
        for (int i = 0; i < C; ++i) {
            L.lb[i] = take();
        }
    }
    for (int j_in = 0; j_in < C; ++j_in) {
        for (int k = 0; k < kHeadKernelSize; ++k) {
            out->head_w[k][j_in] = take();
        }
    }
    out->head_b = take();
    out->head_scale = take();
    return idx == weight_count;
}

static void bound_layer_scales(const FloatA2Weights &fw, float Sx[kNumLayers], float Sz[kNumLayers])
{
    const int C = fw.C;
    for (int li = 0; li < kNumLayers; ++li) {
        const auto &fl = fw.layers[li];
        float max_cw = 1.0e-6f;
        float max_mw = 1.0e-6f;
        for (float v : fl.cw) {
            max_cw = std::max(max_cw, std::fabs(v));
        }
        for (int c = 0; c < C; ++c) {
            max_mw = std::max(max_mw, std::fabs(fl.mw[c]));
        }
        const double denom_z =
            std::max(static_cast<double>(max_cw) / Sx[li], static_cast<double>(max_mw) / kCondScale);
        if (Sz[li] * denom_z > 8000.0) {
            Sz[li] = static_cast<float>(8000.0 / denom_z);
        }
        if (li + 1 < kNumLayers) {
            float max_lw = 1.0e-6f;
            for (int i = 0; i < C * C; ++i) {
                max_lw = std::max(max_lw, std::fabs(fl.lw[i]));
            }
            const double denom_1 = std::max(static_cast<double>(max_lw) / Sz[li], 1.0 / Sx[li]);
            if (Sx[li + 1] * denom_1 > 8000.0) {
                Sx[li + 1] = static_cast<float>(8000.0 / denom_1);
            }
        }
    }
}

static void calibrate_a2(const FloatA2Weights &fw, uint32_t crc, nam_riscv_cal_blob_t *cal,
                         std::vector<float> *out_val_sig, std::vector<float> *out_val_ref,
                         nam_riscv_yield_fn yield_fn, nam_riscv_progress_fn progress_fn)
{
    const int C = fw.C;
    std::memset(cal, 0, sizeof(*cal));
    cal->magic = NAM_RISCV_CACHE_MAGIC;
    cal->version = NAM_RISCV_CACHE_VERSION;
    cal->channels = static_cast<uint32_t>(C);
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

    std::vector<float> lin(static_cast<size_t>(kTotalFrames) * C, 0.0f);
    std::vector<float> hsum(static_cast<size_t>(kTotalFrames) * C, 0.0f);
    std::vector<float> z_buf(static_cast<size_t>(kTotalFrames) * C, 0.0f);

    for (int n = 0; n < kTotalFrames; ++n) {
        for (int c = 0; c < C; ++c) {
            lin[static_cast<size_t>(n) * C + c] = sig[n] * fw.rechannel_w[c];
        }
    }

    float steady_x[kNumLayers][NAM_RISCV_CHANNELS_FULL]{};
    const char *stage_label = (C == NAM_RISCV_CHANNELS_LITE) ? "Calibrating A2-Lite PIE" : "Calibrating A2-Full PIE";

    for (int li = 0; li < kNumLayers; ++li) {
        if (progress_fn != nullptr && (li % 4) == 0) {
            progress_fn(10 + (li * 60) / kNumLayers, stage_label);
        }
        const auto &L = fw.layers[li];

        float max_x = 1.0e-3f;
        for (float v : lin) {
            max_x = std::max(max_x, std::fabs(v));
        }
        cal->mx[li] = max_x * 1.55f;
        std::memcpy(steady_x[li], &lin[static_cast<size_t>(kPreFrames - 1) * C],
                    static_cast<size_t>(C) * sizeof(float));

        float max_z = 1.0e-3f;
        for (int n = 0; n < kTotalFrames; ++n) {
            float acc[NAM_RISCV_CHANNELS_FULL];
            for (int i = 0; i < C; ++i) {
                acc[i] = L.cb[i] + sig[n] * L.mw[i];
            }
            for (int k = 0; k < L.K; ++k) {
                const int src_n = n - (L.K - 1 - k) * L.D;
                if (src_n < 0) {
                    continue;
                }
                const float *x = &lin[static_cast<size_t>(src_n) * C];
                const float *wk = &L.cw[static_cast<size_t>(k) * C * C];
                for (int j_in = 0; j_in < C; ++j_in) {
                    const float xj = x[j_in];
                    const float *row = wk + j_in * C;
                    for (int i = 0; i < C; ++i) {
                        acc[i] += xj * row[i];
                    }
                }
            }
            float *z_dst = &z_buf[static_cast<size_t>(n) * C];
            float *hs_dst = &hsum[static_cast<size_t>(n) * C];
            for (int i = 0; i < C; ++i) {
                max_z = std::max(max_z, std::fabs(acc[i]));
                const float a = (acc[i] >= 0.0f) ? acc[i] : (acc[i] * kLeakySlope);
                z_dst[i] = a;
                hs_dst[i] += a;
            }
        }
        cal->mz[li] = max_z * 1.55f;

        if (li + 1 < kNumLayers) {
            for (int n = 0; n < kTotalFrames; ++n) {
                const float *a = &z_buf[static_cast<size_t>(n) * C];
                float *x_io = &lin[static_cast<size_t>(n) * C];
                float nx[NAM_RISCV_CHANNELS_FULL];
                for (int i = 0; i < C; ++i) {
                    nx[i] = x_io[i] + L.lb[i];
                }
                for (int j_in = 0; j_in < C; ++j_in) {
                    const float aj = a[j_in];
                    const float *row = &L.lw[j_in * C];
                    for (int i = 0; i < C; ++i) {
                        nx[i] += aj * row[i];
                    }
                }
                std::memcpy(x_io, nx, static_cast<size_t>(C) * sizeof(float));
            }
        }

        if (yield_fn != nullptr) {
            yield_fn();
        }
    }

    float Sx_cal[kNumLayers];
    float Sz_cal[kNumLayers];
    for (int li = 0; li < kNumLayers; ++li) {
        Sx_cal[li] = kTargetInt16Peak / std::max(cal->mx[li], 1.0e-3f);
        Sz_cal[li] = kTargetInt16Peak / std::max(cal->mz[li], 1.0e-3f);
    }
    bound_layer_scales(fw, Sx_cal, Sz_cal);
    for (int li = 0; li < kNumLayers; ++li) {
        cal->mx[li] = kTargetInt16Peak / Sx_cal[li];
        cal->mz[li] = kTargetInt16Peak / Sz_cal[li];
        for (int c = 0; c < C; ++c) {
            cal->prewarm_hist[li][c] = round_f32_to_i16(steady_x[li][c] * Sx_cal[li]);
        }
    }
    std::memcpy(cal->prewarm_head, &hsum[static_cast<size_t>(kPreFrames - 1) * C],
                static_cast<size_t>(C) * sizeof(float));

    out_val_sig->assign(sig.begin() + kPreFrames, sig.end());
    out_val_ref->resize(kSweepFrames);
    for (int n = 0; n < kSweepFrames; ++n) {
        const int idx_n = kPreFrames + n;
        float y = fw.head_b;
        for (int k = 0; k < kHeadKernelSize; ++k) {
            const int src_n = idx_n - (kHeadKernelSize - 1 - k);
            const float *hs = &hsum[static_cast<size_t>(src_n) * C];
            for (int c = 0; c < C; ++c) {
                y += hs[c] * fw.head_w[k][c];
            }
        }
        (*out_val_ref)[n] = y * fw.head_scale;
    }
}

} // namespace

struct nam_riscv_model {
    int channels = 0;
    double expected_sample_rate = 48000.0;
    bool has_loudness = false;
    double loudness_db = 0.0;
    int max_buffer_size = 0;
    int active_frames = 0;
    int active_layer = -1;

    nam_riscv_cal_blob_t cal{};
    float rechannel_scaled[NAM_RISCV_CHANNELS_FULL]{};

    struct QuantLayer {
        int K = 0;
        int D = 0;
        int max_lookback = 0;
        int shift_z = 15;
        int shift_1x1 = 15;
        int16_t res_scale_q = 0;
        float inv_Sz = 1.0f;

        /* 8ch AoS: conv_w[K*64], conv_bias[8], l1x1_w[64], l1x1_bias[8], history[(max_lookback+mbs)*8]
         * 3ch SoA: conv_w[3*K*3], conv_bias[3*8], l1x1_w[3*3], l1x1_bias[3*8], hist_plane[0..2][max_lookback+mbs] */
        SramBuf<int16_t> conv_w;
        SramBuf<int16_t> mixin_w;
        SramBuf<int64_t> conv_bias;
        SramBuf<int16_t> l1x1_w;
        SramBuf<int64_t> l1x1_bias;

        SramBuf<int16_t> history_aos;
        SramBuf<int16_t> hist_plane[NAM_RISCV_CHANNELS_LITE];
        int history_cols = 0;
        int write_pos = 0;
    };

    std::array<QuantLayer, kNumLayers> layers{};

    alignas(16) std::array<float, static_cast<size_t>(kHeadKernelSize) * NAM_RISCV_CHANNELS_FULL + 4> head_w_packed{};
    float head_b = 0.0f;
    float head_scale = 1.0f;

    SramBuf<float> head_history;
    int head_history_cols = 0;
    int head_write_pos = 0;

    SramBuf<int16_t> cond_q;
    SramBuf<int16_t> full_lin_q;
    SramBuf<int16_t> full_a_q;
    SramBuf<int16_t> lite_lin_q[NAM_RISCV_CHANNELS_LITE];
    SramBuf<int16_t> lite_a_q[NAM_RISCV_CHANNELS_LITE];
    SramBuf<float> head_sum;
    SramBuf<float> head_out;

    bool init(const FloatA2Weights &fw, double sr, const nam_riscv_cal_blob_t &cblob)
    {
        channels = fw.C;
        expected_sample_rate = sr > 0.0 ? sr : 48000.0;
        cal = cblob;

        float Sx[kNumLayers];
        float Sz[kNumLayers];
        for (int li = 0; li < kNumLayers; ++li) {
            Sx[li] = kTargetInt16Peak / std::max(cal.mx[li], 1.0e-3f);
            Sz[li] = kTargetInt16Peak / std::max(cal.mz[li], 1.0e-3f);
        }
        bound_layer_scales(fw, Sx, Sz);

        for (int c = 0; c < channels; ++c) {
            rechannel_scaled[c] = fw.rechannel_w[c] * Sx[0];
        }

        for (int li = 0; li < kNumLayers; ++li) {
            const auto &fl = fw.layers[li];
            auto &ql = layers[li];
            ql.K = fl.K;
            ql.D = fl.D;
            ql.max_lookback = fl.max_lookback;
            ql.inv_Sz = 1.0f / Sz[li];

            float max_cw = 1.0e-6f;
            float max_mw = 1.0e-6f;
            for (float v : fl.cw) {
                max_cw = std::max(max_cw, std::fabs(v));
            }
            for (int c = 0; c < channels; ++c) {
                max_mw = std::max(max_mw, std::fabs(fl.mw[c]));
            }
            const double req_z =
                std::max(static_cast<double>(max_cw) / Sx[li], static_cast<double>(max_mw) / kCondScale) * Sz[li];
            ql.shift_z = std::clamp(static_cast<int>(std::floor(std::log2(32700.0 / req_z))), 1, 30);
            const double mul_z = static_cast<double>(Sz[li]) * static_cast<double>(1ULL << ql.shift_z);

            if (!ql.conv_w.alloc(fl.cw.size(), "pie_conv_w") ||
                !ql.mixin_w.alloc(NAM_RISCV_CHANNELS_FULL, "pie_mixin_w")) {
                return false;
            }

            if (channels == NAM_RISCV_CHANNELS_FULL) {
                if (!ql.conv_bias.alloc(NAM_RISCV_CHANNELS_FULL, "pie_conv_bias")) {
                    return false;
                }
                for (size_t i = 0; i < fl.cw.size(); ++i) {
                    ql.conv_w.ptr[i] = sat_i16(std::llround(static_cast<double>(fl.cw[i]) * (mul_z / Sx[li])));
                }
                for (int c = 0; c < NAM_RISCV_CHANNELS_FULL; ++c) {
                    ql.mixin_w.ptr[c] = sat_i16(std::llround(static_cast<double>(fl.mw[c]) * (mul_z / kCondScale)));
                    ql.conv_bias.ptr[c] =
                        std::llround(static_cast<double>(fl.cb[c]) * mul_z) + (1LL << (ql.shift_z - 1));
                }
            } else {
                if (!ql.conv_bias.alloc(NAM_RISCV_CHANNELS_LITE * 8, "pie_lite_cbias")) {
                    return false;
                }
                for (int i_out = 0; i_out < NAM_RISCV_CHANNELS_LITE; ++i_out) {
                    for (int k = 0; k < fl.K; ++k) {
                        for (int j_in = 0; j_in < NAM_RISCV_CHANNELS_LITE; ++j_in) {
                            const float w = fl.cw[static_cast<size_t>(k) * 9 + j_in * 3 + i_out];
                            ql.conv_w.ptr[static_cast<size_t>(i_out) * (fl.K * 3) + k * 3 + j_in] =
                                sat_i16(std::llround(static_cast<double>(w) * (mul_z / Sx[li])));
                        }
                    }
                    ql.mixin_w.ptr[i_out] =
                        sat_i16(std::llround(static_cast<double>(fl.mw[i_out]) * (mul_z / kCondScale)));
                    const int64_t bval =
                        std::llround(static_cast<double>(fl.cb[i_out]) * mul_z) + (1LL << (ql.shift_z - 1));
                    for (int lane = 0; lane < 8; ++lane) {
                        ql.conv_bias.ptr[i_out * 8 + lane] = bval;
                    }
                }
            }

            if (li + 1 < kNumLayers) {
                float max_lw = 1.0e-6f;
                for (int i = 0; i < channels * channels; ++i) {
                    max_lw = std::max(max_lw, std::fabs(fl.lw[i]));
                }
                const double req_1x1 = std::max(static_cast<double>(max_lw) / Sz[li], 1.0 / Sx[li]) * Sx[li + 1];
                ql.shift_1x1 = std::clamp(static_cast<int>(std::floor(std::log2(32700.0 / req_1x1))), 1, 30);
                const double mul_1x1 = static_cast<double>(Sx[li + 1]) * static_cast<double>(1ULL << ql.shift_1x1);
                ql.res_scale_q = sat_i16(std::llround(mul_1x1 / Sx[li]));

                if (!ql.l1x1_w.alloc(static_cast<size_t>(channels * channels), "pie_l1x1_w")) {
                    return false;
                }
                if (channels == NAM_RISCV_CHANNELS_FULL) {
                    if (!ql.l1x1_bias.alloc(NAM_RISCV_CHANNELS_FULL, "pie_l1x1_bias")) {
                        return false;
                    }
                    for (int i = 0; i < 64; ++i) {
                        ql.l1x1_w.ptr[i] = sat_i16(std::llround(static_cast<double>(fl.lw[i]) * (mul_1x1 / Sz[li])));
                    }
                    for (int c = 0; c < NAM_RISCV_CHANNELS_FULL; ++c) {
                        ql.l1x1_bias.ptr[c] =
                            std::llround(static_cast<double>(fl.lb[c]) * mul_1x1) + (1LL << (ql.shift_1x1 - 1));
                    }
                } else {
                    if (!ql.l1x1_bias.alloc(NAM_RISCV_CHANNELS_LITE * 8, "pie_lite_lbias")) {
                        return false;
                    }
                    for (int c_out = 0; c_out < NAM_RISCV_CHANNELS_LITE; ++c_out) {
                        for (int j_in = 0; j_in < NAM_RISCV_CHANNELS_LITE; ++j_in) {
                            const float w = fl.lw[j_in * 3 + c_out];
                            ql.l1x1_w.ptr[c_out * 3 + j_in] =
                                sat_i16(std::llround(static_cast<double>(w) * (mul_1x1 / Sz[li])));
                        }
                        const int64_t bval =
                            std::llround(static_cast<double>(fl.lb[c_out]) * mul_1x1) + (1LL << (ql.shift_1x1 - 1));
                        for (int lane = 0; lane < 8; ++lane) {
                            ql.l1x1_bias.ptr[c_out * 8 + lane] = bval;
                        }
                    }
                }
            }
        }

        head_w_packed.fill(0.0f);
        for (int k = 0; k < kHeadKernelSize; ++k) {
            for (int c = 0; c < channels; ++c) {
                head_w_packed[static_cast<size_t>(k) * channels + c] = fw.head_w[k][c];
            }
        }
        head_b = fw.head_b;
        head_scale = fw.head_scale;

        if (!ensure_buffer_size(kMaxBlockFrames)) {
            return false;
        }
        apply_cached_prewarm();
        return true;
    }

    bool ensure_buffer_size(int requested)
    {
        const int mbs = std::max(requested, kMaxBlockFrames);
        if (mbs == max_buffer_size && head_out.ptr != nullptr) {
            return true;
        }

        if (!cond_q.alloc(static_cast<size_t>(mbs) + 8u, "pie_cond_q") ||
            !head_sum.alloc(static_cast<size_t>(mbs) * channels, "pie_head_sum") ||
            !head_out.alloc(static_cast<size_t>(mbs), "pie_head_out")) {
            return false;
        }

        if (channels == NAM_RISCV_CHANNELS_FULL) {
            if (!full_lin_q.alloc(static_cast<size_t>(mbs) * 8u, "pie_full_lin") ||
                !full_a_q.alloc(static_cast<size_t>(mbs) * 8u, "pie_full_a")) {
                return false;
            }
            for (auto &ql : layers) {
                ql.history_cols = ql.max_lookback + mbs;
                if (!ql.history_aos.alloc(static_cast<size_t>(ql.history_cols) * 8u, "pie_hist8")) {
                    return false;
                }
                ql.write_pos = ql.max_lookback;
            }
        } else {
            for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
                if (!lite_lin_q[c].alloc(static_cast<size_t>(mbs) + 8u, "pie_lite_lin") ||
                    !lite_a_q[c].alloc(static_cast<size_t>(mbs) + 8u, "pie_lite_a")) {
                    return false;
                }
            }
            for (auto &ql : layers) {
                ql.history_cols = ql.max_lookback + mbs;
                for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
                    if (!ql.hist_plane[c].alloc(static_cast<size_t>(ql.history_cols) + 8u, "pie_hist3")) {
                        return false;
                    }
                }
                ql.write_pos = ql.max_lookback;
            }
        }

        const int head_look = kHeadKernelSize - 1;
        head_history_cols = head_look + mbs;
        if (!head_history.alloc(static_cast<size_t>(head_history_cols) * channels + 4u, "pie_head_hist")) {
            return false;
        }
        head_write_pos = head_look;
        max_buffer_size = mbs;
        return true;
    }

    void apply_cached_prewarm()
    {
        if (channels == NAM_RISCV_CHANNELS_FULL) {
            for (int li = 0; li < kNumLayers; ++li) {
                auto &ql = layers[li];
                for (int col = 0; col < ql.history_cols; ++col) {
                    std::memcpy(ql.history_aos.ptr + static_cast<size_t>(col) * 8u, cal.prewarm_hist[li],
                                8u * sizeof(int16_t));
                }
                ql.write_pos = ql.max_lookback;
            }
        } else {
            for (int li = 0; li < kNumLayers; ++li) {
                auto &ql = layers[li];
                for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
                    const int16_t v = cal.prewarm_hist[li][c];
                    int16_t *dst = ql.hist_plane[c].ptr;
                    for (int col = 0; col < ql.history_cols; ++col) {
                        dst[col] = v;
                    }
                }
                ql.write_pos = ql.max_lookback;
            }
        }

        for (int col = 0; col < head_history_cols; ++col) {
            std::memcpy(head_history.ptr + static_cast<size_t>(col) * channels, cal.prewarm_head,
                        static_cast<size_t>(channels) * sizeof(float));
        }
        head_write_pos = kHeadKernelSize - 1;
    }

    IRAM_ATTR void ring_write(QuantLayer &ql, int num_frames)
    {
        if (channels == NAM_RISCV_CHANNELS_FULL) {
            if (ql.write_pos + num_frames > ql.history_cols) {
                const int keep = ql.max_lookback;
                std::memmove(ql.history_aos.ptr, ql.history_aos.ptr + static_cast<size_t>(ql.write_pos - keep) * 8u,
                             static_cast<size_t>(keep) * 8u * sizeof(int16_t));
                ql.write_pos = keep;
            }
            std::memcpy(ql.history_aos.ptr + static_cast<size_t>(ql.write_pos) * 8u, full_lin_q.ptr,
                        static_cast<size_t>(num_frames) * 8u * sizeof(int16_t));
            ql.write_pos += num_frames;
        } else {
            if (ql.write_pos + num_frames > ql.history_cols) {
                const int keep = ql.max_lookback;
                for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
                    std::memmove(ql.hist_plane[c].ptr, ql.hist_plane[c].ptr + (ql.write_pos - keep),
                                 static_cast<size_t>(keep) * sizeof(int16_t));
                }
                ql.write_pos = keep;
            }
            for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
                std::memcpy(ql.hist_plane[c].ptr + ql.write_pos, lite_lin_q[c].ptr,
                            static_cast<size_t>(num_frames) * sizeof(int16_t));
            }
            ql.write_pos += num_frames;
        }
    }

    IRAM_ATTR void head_ring_write(int num_frames)
    {
        const int keep = kHeadKernelSize - 1;
        if (head_write_pos + num_frames > head_history_cols) {
            std::memmove(head_history.ptr, head_history.ptr + static_cast<size_t>(head_write_pos - keep) * channels,
                         static_cast<size_t>(keep) * channels * sizeof(float));
            head_write_pos = keep;
        }
        std::memcpy(head_history.ptr + static_cast<size_t>(head_write_pos) * channels, head_sum.ptr,
                    static_cast<size_t>(num_frames) * channels * sizeof(float));
        head_write_pos += num_frames;
    }

    IRAM_ATTR static void slice_trampoline(void *ctx, int begin, int end)
    {
        auto *self = static_cast<nam_riscv_model *>(ctx);
        const int li = self->active_layer;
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

    IRAM_ATTR void run_full_layer_slice(int li, int begin, int end)
    {
        const QuantLayer &ql = layers[li];
        const int frames = end - begin;
        const int base = ql.write_pos - active_frames;

        NamRiscvFullConvArgs cargs = {
            .hist_base = ql.history_aos.ptr + static_cast<size_t>(base + begin) * 8u,
            .conv_w = ql.conv_w.ptr,
            .conv_bias = ql.conv_bias.ptr,
            .mixin_w = ql.mixin_w.ptr,
            .cond_ptr = cond_q.ptr + begin,
            .a_out = full_a_q.ptr + static_cast<size_t>(begin) * 8u,
            .K = ql.K,
            .tap_stride_bytes = ql.D * static_cast<int32_t>(8 * sizeof(int16_t)),
            .shift_z = ql.shift_z,
            .frames = frames,
        };
        nam_riscv_a2_full_conv_leaky_slice(&cargs);

        const int16_t *__restrict a_ptr = full_a_q.ptr + static_cast<size_t>(begin) * 8u;
        float *__restrict hs_ptr = head_sum.ptr + static_cast<size_t>(begin) * 8u;
        const float inv_sz = ql.inv_Sz;
        const int count = frames * 8;
        for (int i = 0; i < count; ++i) {
            hs_ptr[i] += static_cast<float>(a_ptr[i]) * inv_sz;
        }

        if (li + 1 < kNumLayers) {
            NamRiscvFullResArgs rargs = {
                .a_in = full_a_q.ptr + static_cast<size_t>(begin) * 8u,
                .layer_in = full_lin_q.ptr + static_cast<size_t>(begin) * 8u,
                .l1x1_w = ql.l1x1_w.ptr,
                .l1x1_bias = ql.l1x1_bias.ptr,
                .res_scale_q = ql.res_scale_q,
                .shift_1x1 = ql.shift_1x1,
                .frames = frames,
            };
            nam_riscv_a2_full_l1x1_residual_slice(&rargs);
        }
    }

    IRAM_ATTR void run_lite_layer_slice(int li, int begin, int end)
    {
        const QuantLayer &ql = layers[li];
        const int frames = end - begin;
        const int groups8 = frames >> 3;
        const int vec_frames = groups8 << 3;
        const int base = ql.write_pos - active_frames;

        if (groups8 > 0) {
            NamRiscvLiteConvArgs cargs = {
                .hist_c0 = ql.hist_plane[0].ptr + base + begin,
                .hist_c1 = ql.hist_plane[1].ptr + base + begin,
                .hist_c2 = ql.hist_plane[2].ptr + base + begin,
                .conv_w = ql.conv_w.ptr,
                .conv_bias_rep = ql.conv_bias.ptr,
                .mixin_w = ql.mixin_w.ptr,
                .cond_ptr = cond_q.ptr + begin,
                .a_out_c0 = lite_a_q[0].ptr + begin,
                .a_out_c1 = lite_a_q[1].ptr + begin,
                .a_out_c2 = lite_a_q[2].ptr + begin,
                .K = ql.K,
                .tap_stride_bytes = ql.D * static_cast<int32_t>(sizeof(int16_t)),
                .shift_z = ql.shift_z,
                .groups8 = groups8,
            };
            nam_riscv_a2_lite_conv_leaky_slice(&cargs);
        }

        /* Exact int64 tail for any non-multiple-of-8 frame count. */
        for (int f = begin + vec_frames; f < end; ++f) {
            for (int i_out = 0; i_out < 3; ++i_out) {
                int64_t qacc =
                    ql.conv_bias.ptr[i_out * 8] + static_cast<int64_t>(cond_q.ptr[f]) * ql.mixin_w.ptr[i_out];
                const int16_t *w_ch = ql.conv_w.ptr + i_out * (ql.K * 3);
                for (int k = 0; k < ql.K; ++k) {
                    const int col = base + f - (ql.K - 1 - k) * ql.D;
                    qacc += static_cast<int64_t>(ql.hist_plane[0].ptr[col]) * w_ch[k * 3 + 0];
                    qacc += static_cast<int64_t>(ql.hist_plane[1].ptr[col]) * w_ch[k * 3 + 1];
                    qacc += static_cast<int64_t>(ql.hist_plane[2].ptr[col]) * w_ch[k * 3 + 2];
                }
                lite_a_q[i_out].ptr[f] = leaky_relu_q16(sat_i16(qacc >> ql.shift_z));
            }
        }

        const int16_t *__restrict a0 = lite_a_q[0].ptr + begin;
        const int16_t *__restrict a1 = lite_a_q[1].ptr + begin;
        const int16_t *__restrict a2 = lite_a_q[2].ptr + begin;
        float *__restrict hs = head_sum.ptr + static_cast<size_t>(begin) * 3u;
        const float inv_sz = ql.inv_Sz;
        for (int i = 0; i < frames; ++i) {
            hs[i * 3 + 0] += static_cast<float>(a0[i]) * inv_sz;
            hs[i * 3 + 1] += static_cast<float>(a1[i]) * inv_sz;
            hs[i * 3 + 2] += static_cast<float>(a2[i]) * inv_sz;
        }

        if (li + 1 < kNumLayers) {
            if (groups8 > 0) {
                NamRiscvLiteResArgs rargs = {
                    .a_in_c0 = lite_a_q[0].ptr + begin,
                    .a_in_c1 = lite_a_q[1].ptr + begin,
                    .a_in_c2 = lite_a_q[2].ptr + begin,
                    .lin_c0 = lite_lin_q[0].ptr + begin,
                    .lin_c1 = lite_lin_q[1].ptr + begin,
                    .lin_c2 = lite_lin_q[2].ptr + begin,
                    .l1x1_w = ql.l1x1_w.ptr,
                    .l1x1_bias_rep = ql.l1x1_bias.ptr,
                    .res_scale_q = ql.res_scale_q,
                    .shift_1x1 = ql.shift_1x1,
                    .groups8 = groups8,
                };
                nam_riscv_a2_lite_l1x1_residual_slice(&rargs);
            }

            for (int f = begin + vec_frames; f < end; ++f) {
                const int16_t av0 = lite_a_q[0].ptr[f];
                const int16_t av1 = lite_a_q[1].ptr[f];
                const int16_t av2 = lite_a_q[2].ptr[f];
                for (int c_out = 0; c_out < 3; ++c_out) {
                    int64_t qacc = ql.l1x1_bias.ptr[c_out * 8] +
                                   static_cast<int64_t>(lite_lin_q[c_out].ptr[f]) * ql.res_scale_q;
                    const int16_t *w_row = ql.l1x1_w.ptr + c_out * 3;
                    qacc += static_cast<int64_t>(av0) * w_row[0];
                    qacc += static_cast<int64_t>(av1) * w_row[1];
                    qacc += static_cast<int64_t>(av2) * w_row[2];
                    lite_lin_q[c_out].ptr[f] = sat_i16(qacc >> ql.shift_1x1);
                }
            }
        }
    }

    IRAM_ATTR void run_head_slice(int begin, int end)
    {
        const int base = head_write_pos - active_frames;
        const int dot_len = kHeadKernelSize * channels;
        const float *__restrict w_packed = head_w_packed.data();
        const float *__restrict h_hist = head_history.ptr;
        float *__restrict out = head_out.ptr;
        const float hb = head_b;
        const float hscale = head_scale;

        for (int f = begin; f < end; ++f) {
            const float *window = h_hist + static_cast<size_t>(base + f - (kHeadKernelSize - 1)) * channels;
            float dot = 0.0f;
            (void)dsps_dotprod_f32(w_packed, window, &dot, dot_len);
            out[f] = (hb + dot) * hscale;
        }
    }

    IRAM_ATTR void forward_block(const float *in0, float *out0, int num_frames)
    {
        if (num_frames <= 0) {
            return;
        }
        if (num_frames > max_buffer_size) {
            if (!ensure_buffer_size(num_frames)) {
                std::memset(out0, 0, static_cast<size_t>(num_frames) * sizeof(float));
                return;
            }
            apply_cached_prewarm();
        }
        active_frames = num_frames;

        int16_t *__restrict cq = cond_q.ptr;
        if (channels == NAM_RISCV_CHANNELS_FULL) {
            int16_t *__restrict lq = full_lin_q.ptr;
            for (int f = 0; f < num_frames; ++f) {
                const float x = in0[f];
                cq[f] = round_f32_to_i16(x * kCondScale);
                int16_t *dst = lq + static_cast<size_t>(f) * 8u;
                for (int c = 0; c < 8; ++c) {
                    dst[c] = round_f32_to_i16(x * rechannel_scaled[c]);
                }
            }
        } else {
            int16_t *__restrict l0 = lite_lin_q[0].ptr;
            int16_t *__restrict l1 = lite_lin_q[1].ptr;
            int16_t *__restrict l2 = lite_lin_q[2].ptr;
            const float r0 = rechannel_scaled[0];
            const float r1 = rechannel_scaled[1];
            const float r2 = rechannel_scaled[2];
            for (int f = 0; f < num_frames; ++f) {
                const float x = in0[f];
                cq[f] = round_f32_to_i16(x * kCondScale);
                l0[f] = round_f32_to_i16(x * r0);
                l1[f] = round_f32_to_i16(x * r1);
                l2[f] = round_f32_to_i16(x * r2);
            }
        }

        std::memset(head_sum.ptr, 0, static_cast<size_t>(num_frames) * channels * sizeof(float));

        nam_riscv_parallel_runner_fn runner = s_parallel_runner;
        for (int li = 0; li < kNumLayers; ++li) {
            ring_write(layers[li], num_frames);
            active_layer = li;
            if (runner != nullptr && num_frames == 64) {
                runner(&nam_riscv_model::slice_trampoline, this);
            } else {
                slice_trampoline(this, 0, num_frames);
            }
        }

        head_ring_write(num_frames);
        active_layer = -1;
        if (runner != nullptr && num_frames == 64) {
            runner(&nam_riscv_model::slice_trampoline, this);
        } else {
            run_head_slice(0, num_frames);
        }

        std::memcpy(out0, head_out.ptr, static_cast<size_t>(num_frames) * sizeof(float));
    }
};

void nam_riscv_set_parallel_runner(nam_riscv_parallel_runner_fn runner)
{
    s_parallel_runner = runner;
}

static int run_self_test_8ch()
{
    constexpr int kK = 15;
    constexpr int kD = 3;
    constexpr int kLook = (kK - 1) * kD;
    constexpr int kFrames = 16;
    constexpr int kHistCols = kLook + kFrames;
    constexpr int kShiftZ = 18;
    constexpr int kShift1x1 = 19;

    alignas(16) int16_t hist[kHistCols * 8];
    alignas(16) int16_t conv_w[kK * 64];
    alignas(16) int64_t conv_bias[8];
    alignas(16) int16_t mixin_w[8];
    alignas(16) int16_t cond_q[kFrames];
    alignas(16) int16_t a_asm[kFrames * 8]{};
    alignas(16) int16_t a_ref[kFrames * 8]{};
    alignas(16) int16_t lin_asm[kFrames * 8];
    alignas(16) int16_t lin_ref[kFrames * 8];
    alignas(16) int16_t l1x1_w[64];
    alignas(16) int64_t l1x1_bias[8];

    uint32_t rng = 0x5A17C3E9u;
    auto next_i16 = [&](int mod) -> int16_t {
        rng = rng * 1664525u + 1013904223u;
        return static_cast<int16_t>(static_cast<int32_t>((rng >> 16) % static_cast<uint32_t>(2 * mod + 1)) - mod);
    };

    for (int i = 0; i < kHistCols * 8; ++i) {
        hist[i] = next_i16(12000);
    }
    for (int i = 0; i < kK * 64; ++i) {
        conv_w[i] = next_i16(6000);
    }
    for (int c = 0; c < 8; ++c) {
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
    for (int i = 0; i < kFrames * 8; ++i) {
        lin_asm[i] = lin_ref[i] = next_i16(10000);
    }

    NamRiscvFullConvArgs cargs = {
        .hist_base = hist + kLook * 8,
        .conv_w = conv_w,
        .conv_bias = conv_bias,
        .mixin_w = mixin_w,
        .cond_ptr = cond_q,
        .a_out = a_asm,
        .K = kK,
        .tap_stride_bytes = kD * static_cast<int32_t>(8 * sizeof(int16_t)),
        .shift_z = kShiftZ,
        .frames = kFrames,
    };
    nam_riscv_a2_full_conv_leaky_slice(&cargs);

    for (int f = 0; f < kFrames; ++f) {
        int64_t qacc[8];
        for (int i = 0; i < 8; ++i) {
            qacc[i] = conv_bias[i] + static_cast<int64_t>(cond_q[f]) * mixin_w[i];
        }
        for (int k = 0; k < kK; ++k) {
            const int col = kLook + f - (kK - 1 - k) * kD;
            const int16_t *x = hist + col * 8;
            const int16_t *wk = conv_w + k * 64;
            for (int j_in = 0; j_in < 8; ++j_in) {
                for (int i = 0; i < 8; ++i) {
                    qacc[i] += static_cast<int64_t>(x[j_in]) * wk[j_in * 8 + i];
                }
            }
        }
        for (int i = 0; i < 8; ++i) {
            a_ref[f * 8 + i] = leaky_relu_q16(sat_i16(qacc[i] >> kShiftZ));
        }
    }

    const int16_t res_scale_q = 14500;
    NamRiscvFullResArgs rargs = {
        .a_in = a_asm,
        .layer_in = lin_asm,
        .l1x1_w = l1x1_w,
        .l1x1_bias = l1x1_bias,
        .res_scale_q = res_scale_q,
        .shift_1x1 = kShift1x1,
        .frames = kFrames,
    };
    nam_riscv_a2_full_l1x1_residual_slice(&rargs);

    for (int f = 0; f < kFrames; ++f) {
        int64_t qacc2[8];
        for (int i = 0; i < 8; ++i) {
            qacc2[i] = l1x1_bias[i] + static_cast<int64_t>(lin_ref[f * 8 + i]) * res_scale_q;
        }
        const int16_t *aq = a_ref + f * 8;
        for (int j_in = 0; j_in < 8; ++j_in) {
            for (int i = 0; i < 8; ++i) {
                qacc2[i] += static_cast<int64_t>(aq[j_in]) * l1x1_w[j_in * 8 + i];
            }
        }
        for (int i = 0; i < 8; ++i) {
            lin_ref[f * 8 + i] = sat_i16(qacc2[i] >> kShift1x1);
        }
    }

    int max_diff = 0;
    for (int i = 0; i < kFrames * 8; ++i) {
        max_diff = std::max(max_diff, std::abs(static_cast<int>(a_asm[i]) - static_cast<int>(a_ref[i])));
        max_diff = std::max(max_diff, std::abs(static_cast<int>(lin_asm[i]) - static_cast<int>(lin_ref[i])));
    }
    return max_diff;
}

static int run_self_test_3ch()
{
    constexpr int kK = 15;
    constexpr int kD = 3; /* Odd dilation exercises misaligned 128-bit planar vector loads. */
    constexpr int kLook = (kK - 1) * kD;
    constexpr int kFrames = 16;
    constexpr int kGroups8 = kFrames / 8;
    constexpr int kHistCols = kLook + kFrames + 8;
    constexpr int kShiftZ = 18;
    constexpr int kShift1x1 = 19;

    alignas(16) int16_t hist[3][kHistCols]{};
    alignas(16) int16_t conv_w[3 * kK * 3];
    alignas(16) int64_t conv_bias_rep[3 * 8];
    alignas(16) int16_t mixin_w[4]{};
    alignas(16) int16_t cond_q[kFrames];
    alignas(16) int16_t a_asm[3][kFrames]{};
    alignas(16) int16_t a_ref[3][kFrames]{};
    alignas(16) int16_t lin_asm[3][kFrames];
    alignas(16) int16_t lin_ref[3][kFrames];
    alignas(16) int16_t l1x1_w[3 * 3];
    alignas(16) int64_t l1x1_bias_rep[3 * 8];

    uint32_t rng = 0x9E3779B9u;
    auto next_i16 = [&](int mod) -> int16_t {
        rng = rng * 1664525u + 1013904223u;
        return static_cast<int16_t>(static_cast<int32_t>((rng >> 16) % static_cast<uint32_t>(2 * mod + 1)) - mod);
    };

    for (int c = 0; c < 3; ++c) {
        for (int col = 0; col < kHistCols; ++col) {
            hist[c][col] = next_i16(12000);
        }
    }
    for (int i = 0; i < 3 * kK * 3; ++i) {
        conv_w[i] = next_i16(6000);
    }
    for (int c = 0; c < 3; ++c) {
        const int64_t cb = static_cast<int64_t>(next_i16(4000)) * (1LL << kShiftZ) + (1LL << (kShiftZ - 1));
        const int64_t lb = static_cast<int64_t>(next_i16(3000)) * (1LL << kShift1x1) + (1LL << (kShift1x1 - 1));
        for (int lane = 0; lane < 8; ++lane) {
            conv_bias_rep[c * 8 + lane] = cb;
            l1x1_bias_rep[c * 8 + lane] = lb;
        }
        mixin_w[c] = next_i16(6000);
    }
    for (int f = 0; f < kFrames; ++f) {
        cond_q[f] = next_i16(8192);
        for (int c = 0; c < 3; ++c) {
            lin_asm[c][f] = lin_ref[c][f] = next_i16(10000);
        }
    }
    for (int i = 0; i < 9; ++i) {
        l1x1_w[i] = next_i16(7000);
    }

    NamRiscvLiteConvArgs cargs = {
        .hist_c0 = &hist[0][kLook],
        .hist_c1 = &hist[1][kLook],
        .hist_c2 = &hist[2][kLook],
        .conv_w = conv_w,
        .conv_bias_rep = conv_bias_rep,
        .mixin_w = mixin_w,
        .cond_ptr = cond_q,
        .a_out_c0 = a_asm[0],
        .a_out_c1 = a_asm[1],
        .a_out_c2 = a_asm[2],
        .K = kK,
        .tap_stride_bytes = kD * static_cast<int32_t>(sizeof(int16_t)),
        .shift_z = kShiftZ,
        .groups8 = kGroups8,
    };
    nam_riscv_a2_lite_conv_leaky_slice(&cargs);

    for (int f = 0; f < kFrames; ++f) {
        for (int i_out = 0; i_out < 3; ++i_out) {
            int64_t qacc = conv_bias_rep[i_out * 8] + static_cast<int64_t>(cond_q[f]) * mixin_w[i_out];
            const int16_t *w_ch = conv_w + i_out * (kK * 3);
            for (int k = 0; k < kK; ++k) {
                const int col = kLook + f - (kK - 1 - k) * kD;
                qacc += static_cast<int64_t>(hist[0][col]) * w_ch[k * 3 + 0];
                qacc += static_cast<int64_t>(hist[1][col]) * w_ch[k * 3 + 1];
                qacc += static_cast<int64_t>(hist[2][col]) * w_ch[k * 3 + 2];
            }
            a_ref[i_out][f] = leaky_relu_q16(sat_i16(qacc >> kShiftZ));
        }
    }

    const int16_t res_scale_q = 14500;
    NamRiscvLiteResArgs rargs = {
        .a_in_c0 = a_asm[0],
        .a_in_c1 = a_asm[1],
        .a_in_c2 = a_asm[2],
        .lin_c0 = lin_asm[0],
        .lin_c1 = lin_asm[1],
        .lin_c2 = lin_asm[2],
        .l1x1_w = l1x1_w,
        .l1x1_bias_rep = l1x1_bias_rep,
        .res_scale_q = res_scale_q,
        .shift_1x1 = kShift1x1,
        .groups8 = kGroups8,
    };
    nam_riscv_a2_lite_l1x1_residual_slice(&rargs);

    for (int f = 0; f < kFrames; ++f) {
        for (int c_out = 0; c_out < 3; ++c_out) {
            int64_t qacc =
                l1x1_bias_rep[c_out * 8] + static_cast<int64_t>(lin_ref[c_out][f]) * res_scale_q;
            const int16_t *w_row = l1x1_w + c_out * 3;
            qacc += static_cast<int64_t>(a_ref[0][f]) * w_row[0];
            qacc += static_cast<int64_t>(a_ref[1][f]) * w_row[1];
            qacc += static_cast<int64_t>(a_ref[2][f]) * w_row[2];
            lin_ref[c_out][f] = sat_i16(qacc >> kShift1x1);
        }
    }

    int max_diff = 0;
    for (int c = 0; c < 3; ++c) {
        for (int f = 0; f < kFrames; ++f) {
            max_diff = std::max(max_diff, std::abs(static_cast<int>(a_asm[c][f]) - static_cast<int>(a_ref[c][f])));
            max_diff = std::max(max_diff, std::abs(static_cast<int>(lin_asm[c][f]) - static_cast<int>(lin_ref[c][f])));
        }
    }
    return max_diff;
}

bool nam_riscv_self_test(int *out_max_lsb_diff)
{
    const int diff8 = run_self_test_8ch();
    const int diff3 = run_self_test_3ch();
    const int max_diff = std::max(diff8, diff3);
    if (out_max_lsb_diff != nullptr) {
        *out_max_lsb_diff = max_diff;
    }
    return max_diff <= 1;
}

esp_err_t nam_riscv_create_a2(const float *weights, size_t weight_count, int channels, double expected_sample_rate,
                              const nam_riscv_cal_blob_t *cached_cal, nam_riscv_cal_blob_t *out_cal,
                              nam_riscv_yield_fn yield_fn, nam_riscv_progress_fn progress_fn,
                              nam_riscv_model_t **out_model, char *err_buf, size_t err_len)
{
    if (err_buf != nullptr && err_len > 0) {
        err_buf[0] = '\0';
    }
    if (weights == nullptr || out_model == nullptr) {
        write_err(err_buf, err_len, "Invalid arguments");
        return ESP_ERR_INVALID_ARG;
    }
    *out_model = nullptr;

    FloatA2Weights fw;
    if (!unpack_a2_weights(weights, weight_count, channels, &fw, err_buf, err_len)) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint32_t crc = crc32_floats(weights, weight_count);
    nam_riscv_cal_blob_t cal{};

    if (cached_cal != nullptr && cached_cal->magic == NAM_RISCV_CACHE_MAGIC &&
        cached_cal->version == NAM_RISCV_CACHE_VERSION && cached_cal->channels == static_cast<uint32_t>(channels) &&
        cached_cal->weights_crc32 == crc) {
        cal = *cached_cal;
        auto model = std::unique_ptr<nam_riscv_model>(new (std::nothrow) nam_riscv_model());
        if (!model || !model->init(fw, expected_sample_rate, cal)) {
            write_err(err_buf, err_len, "Insufficient L2MEM/PSRAM for %dch PIE model", channels);
            return ESP_ERR_NO_MEM;
        }
        if (out_cal != nullptr) {
            *out_cal = cal;
        }
        *out_model = model.release();
        return ESP_OK;
    }

    std::vector<float> val_sig;
    std::vector<float> val_ref;
    calibrate_a2(fw, crc, &cal, &val_sig, &val_ref, yield_fn, progress_fn);

    if (progress_fn != nullptr) {
        progress_fn(80, "Verifying PIE Xesppie accuracy");
    }

    auto model = std::unique_ptr<nam_riscv_model>(new (std::nothrow) nam_riscv_model());
    if (!model || !model->init(fw, expected_sample_rate, cal)) {
        write_err(err_buf, err_len, "Insufficient L2MEM/PSRAM for %dch PIE model", channels);
        return ESP_ERR_NO_MEM;
    }

    /* Temporarily bypass dual-core slice runner during worker-thread RMS validation. */
    const nam_riscv_parallel_runner_fn saved_runner = s_parallel_runner;
    s_parallel_runner = nullptr;

    double err_sq = 0.0;
    const size_t n_frames = val_sig.size();
    alignas(16) float in_blk[kMaxBlockFrames]{};
    alignas(16) float out_blk[kMaxBlockFrames]{};
    for (size_t off = 0; off + kMaxBlockFrames <= n_frames; off += kMaxBlockFrames) {
        std::memcpy(in_blk, val_sig.data() + off, kMaxBlockFrames * sizeof(float));
        model->forward_block(in_blk, out_blk, kMaxBlockFrames);
        for (int i = 0; i < kMaxBlockFrames; ++i) {
            const double d = static_cast<double>(out_blk[i]) - static_cast<double>(val_ref[off + i]);
            err_sq += d * d;
        }
        if (yield_fn != nullptr) {
            yield_fn();
        }
    }
    s_parallel_runner = saved_runner;

    cal.rms_error = static_cast<float>(std::sqrt(err_sq / static_cast<double>(n_frames)));
    model->cal.rms_error = cal.rms_error;
    model->apply_cached_prewarm();

    if (out_cal != nullptr) {
        *out_cal = cal;
    }
    *out_model = model.release();
    return ESP_OK;
}

esp_err_t nam_riscv_inspect_file(const char *path, float slim_value, nam_riscv_meta_t *out_meta, char *err_buf,
                                 size_t err_len)
{
    if (err_buf != nullptr && err_len > 0) {
        err_buf[0] = '\0';
    }
    if (path == nullptr || out_meta == nullptr) {
        write_err(err_buf, err_len, "Invalid arguments");
        return ESP_ERR_INVALID_ARG;
    }
    std::memset(out_meta, 0, sizeof(*out_meta));

    RawFileBuf raw;
    if (!load_raw_file(path, &raw, err_buf, err_len)) {
        return ESP_FAIL;
    }

    if (has_namb_extension(path)) {
        return nam_riscv_detail::parse_namb_buffer(raw.data, raw.size, false, nullptr, out_meta, err_buf, err_len);
    }
    return nam_riscv_detail::parse_nam_json_buffer(reinterpret_cast<const char *>(raw.data), raw.size, slim_value,
                                                   false, nullptr, out_meta, err_buf, err_len);
}

esp_err_t nam_riscv_load_file(const char *path, float slim_value, const nam_riscv_cal_blob_t *cached_cal,
                              nam_riscv_cal_blob_t *out_cal, nam_riscv_yield_fn yield_fn,
                              nam_riscv_progress_fn progress_fn, nam_riscv_model_t **out_model,
                              nam_riscv_meta_t *out_meta, char *err_buf, size_t err_len)
{
    if (err_buf != nullptr && err_len > 0) {
        err_buf[0] = '\0';
    }
    if (path == nullptr || out_model == nullptr) {
        write_err(err_buf, err_len, "Invalid arguments");
        return ESP_ERR_INVALID_ARG;
    }
    *out_model = nullptr;

    RawFileBuf raw;
    if (!load_raw_file(path, &raw, err_buf, err_len)) {
        return ESP_FAIL;
    }
    if (yield_fn != nullptr) {
        yield_fn();
    }

    nam_riscv_meta_t meta{};
    std::vector<float> weights;
    esp_err_t parse_rc = ESP_OK;
    if (has_namb_extension(path)) {
        parse_rc = nam_riscv_detail::parse_namb_buffer(raw.data, raw.size, true, &weights, &meta, err_buf, err_len);
    } else {
        parse_rc = nam_riscv_detail::parse_nam_json_buffer(reinterpret_cast<const char *>(raw.data), raw.size,
                                                           slim_value, true, &weights, &meta, err_buf, err_len);
    }

    /* Release raw file buffer before allocating L2MEM model buffers. */
    if (raw.data != nullptr) {
        heap_caps_free(raw.data);
        raw.data = nullptr;
    }

    if (parse_rc != ESP_OK) {
        return parse_rc;
    }
    if (yield_fn != nullptr) {
        yield_fn();
    }

    nam_riscv_cal_blob_t produced{};
    nam_riscv_model_t *model = nullptr;
    const esp_err_t build_rc =
        nam_riscv_create_a2(weights.data(), weights.size(), meta.channels, meta.sample_rate_hz, cached_cal, &produced,
                            yield_fn, progress_fn, &model, err_buf, err_len);
    std::vector<float>().swap(weights);

    if (build_rc != ESP_OK || model == nullptr) {
        return build_rc != ESP_OK ? build_rc : ESP_FAIL;
    }

    if (meta.has_loudness) {
        nam_riscv_set_loudness(model, meta.loudness_db);
    }
    meta.rms_error = produced.rms_error;

    if (out_cal != nullptr) {
        *out_cal = produced;
    }
    if (out_meta != nullptr) {
        *out_meta = meta;
    }
    *out_model = model;
    return ESP_OK;
}

void nam_riscv_reset(nam_riscv_model_t *model, double sample_rate_hz, int max_frames)
{
    if (model == nullptr) {
        return;
    }
    (void)sample_rate_hz;
    (void)model->ensure_buffer_size(max_frames);
    model->apply_cached_prewarm();
}

void nam_riscv_prewarm(nam_riscv_model_t *model)
{
    if (model != nullptr) {
        model->apply_cached_prewarm();
    }
}

IRAM_ATTR void nam_riscv_process(nam_riscv_model_t *model, const float *input, float *output, int num_frames)
{
    if (model == nullptr || input == nullptr || output == nullptr || num_frames <= 0) {
        return;
    }
    model->forward_block(input, output, num_frames);
}

int nam_riscv_get_channels(const nam_riscv_model_t *model)
{
    return model != nullptr ? model->channels : 0;
}

double nam_riscv_get_expected_sample_rate(const nam_riscv_model_t *model)
{
    return model != nullptr ? model->expected_sample_rate : 0.0;
}

bool nam_riscv_has_loudness(const nam_riscv_model_t *model)
{
    return model != nullptr && model->has_loudness;
}

double nam_riscv_get_loudness(const nam_riscv_model_t *model)
{
    return (model != nullptr && model->has_loudness) ? model->loudness_db : 0.0;
}

void nam_riscv_set_loudness(nam_riscv_model_t *model, double loudness_db)
{
    if (model != nullptr) {
        model->has_loudness = true;
        model->loudness_db = loudness_db;
    }
}

void nam_riscv_free(nam_riscv_model_t *model)
{
    delete model;
}
