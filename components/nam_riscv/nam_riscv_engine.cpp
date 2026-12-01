#include "nam_riscv.h"
#include "nam_riscv_internal.h"

#include "esp_heap_caps.h"
#include "esp_log.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <strings.h>
#include <vector>

static const char *TAG = "nam_riscv";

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
    } layers[NAM_RISCV_NUM_LAYERS];
    float head_w[NAM_RISCV_HEAD_KERNEL_SIZE][NAM_RISCV_CHANNELS_FULL]{};
    float head_b = 0.0f;
    float head_scale = 1.0f;
};

namespace {

using nam_riscv_detail::align_up;
using nam_riscv_detail::kCondScale;
using nam_riscv_detail::kDilations;
using nam_riscv_detail::kHeadKernelSize;
using nam_riscv_detail::kKernelSizes;
using nam_riscv_detail::kL1CacheLineBytes;
using nam_riscv_detail::kL2CacheLineBytes;
using nam_riscv_detail::kLeakySlope;
using nam_riscv_detail::kMaxBlockFrames;
using nam_riscv_detail::kNumLayers;
using nam_riscv_detail::leaky_relu_q16;
using nam_riscv_detail::round_f32_to_i16;
using nam_riscv_detail::sat_i16;
using nam_riscv_detail::write_err;

constexpr float kTargetInt16Peak = 28000.0f;
constexpr size_t kDmaReserveBytes = 24 * 1024;
constexpr int kMaxAllowedBufferFrames = 16384;

struct NamModelDeleter {
    void operator()(nam_riscv_model *m) const { nam_riscv_free(m); }
};
using ScopedNamModel = std::unique_ptr<nam_riscv_model, NamModelDeleter>;

/* Deterministic two-pass arena cursor: pass `base = nullptr` to compute exact aligned byte size,
 * then pass allocated `base` + `cap` to slice aligned sub-buffers without heap header gaps. */
struct ArenaCursor {
    uint8_t *base = nullptr;
    size_t offset = 0;
    size_t cap = 0;
    bool ok = true;

    template <typename T>
    T *carve(size_t count, size_t alignment)
    {
        offset = align_up(offset, alignment);
        const size_t bytes = align_up(count * sizeof(T), alignment);
        if (base != nullptr) {
            if (offset + bytes > cap) {
                ok = false;
                return nullptr;
            }
            T *p = reinterpret_cast<T *>(base + offset);
            offset += bytes;
            return p;
        }
        offset += bytes;
        return nullptr;
    }
};

/* Require MALLOC_CAP_DMA so allocations stay in HP L2MEM (0x4FFxxxxx) and never land in
 * LP RTCRAM/SPM (inaccessible to 128-bit PIE vector loads), preserving 24 KiB for SDMMC DMA. */
static void *try_alloc_l2mem_strict(size_t alignment, size_t raw_bytes)
{
    if (raw_bytes == 0) {
        return nullptr;
    }
    const size_t bytes = align_up(raw_bytes, alignment);
    const uint32_t l2mem_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT;
    if (heap_caps_get_free_size(l2mem_caps) < bytes + kDmaReserveBytes) {
        return nullptr;
    }
    void *ptr = heap_caps_aligned_alloc(alignment, bytes, l2mem_caps);
    if (ptr != nullptr) {
        std::memset(ptr, 0, bytes);
    }
    return ptr;
}

static void *alloc_aligned_prefer_l2mem(size_t alignment, size_t raw_bytes, const char *name, bool *out_in_sram)
{
    if (raw_bytes == 0) {
        if (out_in_sram != nullptr) {
            *out_in_sram = true;
        }
        return nullptr;
    }
    const size_t bytes = align_up(raw_bytes, alignment);
    void *ptr = try_alloc_l2mem_strict(alignment, bytes);
    if (ptr != nullptr) {
        if (out_in_sram != nullptr) {
            *out_in_sram = true;
        }
        return ptr;
    }

#if CONFIG_SPIRAM
    ptr = heap_caps_aligned_alloc(alignment, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ptr != nullptr) {
        ESP_LOGW(TAG, "SPIRAM fallback for %s (%u bytes)", name, static_cast<unsigned>(bytes));
    }
#else
    ptr = heap_caps_aligned_alloc(alignment, bytes, MALLOC_CAP_8BIT);
#endif
    if (ptr == nullptr) {
        ESP_LOGE(TAG, "allocation failed for %s (%u bytes)", name, static_cast<unsigned>(bytes));
        if (out_in_sram != nullptr) {
            *out_in_sram = false;
        }
        return nullptr;
    }
    std::memset(ptr, 0, bytes);
    if (out_in_sram != nullptr) {
        *out_in_sram = false;
    }
    return ptr;
}

struct ParamWritePtrs {
    int64_t *conv_bias[kNumLayers]{};
    int16_t *conv_w[kNumLayers]{};
    int64_t *l1x1_bias[kNumLayers]{};
    int16_t *l1x1_w[kNumLayers]{};
    float *head_w_ch = nullptr;
};

static void layout_param_tensors(ArenaCursor &cur, int channels, ParamWritePtrs *out)
{
    const size_t bias_elems = (channels == NAM_RISCV_CHANNELS_FULL) ? 8u : 24u;
    for (int li = 0; li < kNumLayers; ++li) {
        const size_t conv_elems = static_cast<size_t>(kKernelSizes[li] * channels * channels);
        int64_t *cb = cur.carve<int64_t>(bias_elems, kL1CacheLineBytes);
        int16_t *cw = cur.carve<int16_t>(conv_elems, kL1CacheLineBytes);
        int64_t *lb = nullptr;
        int16_t *lw = nullptr;
        if (li + 1 < kNumLayers) {
            const size_t l1_elems = static_cast<size_t>(channels * channels);
            lb = cur.carve<int64_t>(bias_elems, kL1CacheLineBytes);
            lw = cur.carve<int16_t>(l1_elems, kL1CacheLineBytes);
        }
        if (out != nullptr) {
            out->conv_bias[li] = cb;
            out->conv_w[li] = cw;
            out->l1x1_bias[li] = lb;
            out->l1x1_w[li] = lw;
        }
    }
    float *hw = cur.carve<float>(static_cast<size_t>(channels * kHeadKernelSize), kL2CacheLineBytes);
    if (out != nullptr) {
        out->head_w_ch = hw;
    }
}

static void layout_workspaces_and_head(ArenaCursor &cur, int channels, int mbs, nam_riscv_model *m)
{
    int16_t *cq = cur.carve<int16_t>(static_cast<size_t>(mbs) + 8u, kL1CacheLineBytes);
    float *hsum = cur.carve<float>(static_cast<size_t>(mbs * channels), kL2CacheLineBytes);
    float *hout = cur.carve<float>(static_cast<size_t>(mbs), kL2CacheLineBytes);

    int16_t *flin = nullptr;
    int16_t *fa = nullptr;
    int16_t *llin[NAM_RISCV_CHANNELS_LITE]{};
    int16_t *la[NAM_RISCV_CHANNELS_LITE]{};

    if (channels == NAM_RISCV_CHANNELS_FULL) {
        flin = cur.carve<int16_t>(static_cast<size_t>(mbs) * 8u, kL2CacheLineBytes);
        fa = cur.carve<int16_t>(static_cast<size_t>(mbs) * 8u, kL2CacheLineBytes);
    } else {
        for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
            llin[c] = cur.carve<int16_t>(static_cast<size_t>(mbs) + 8u, kL1CacheLineBytes);
            la[c] = cur.carve<int16_t>(static_cast<size_t>(mbs) + 8u, kL1CacheLineBytes);
        }
    }

    const int hh_cols = (kHeadKernelSize - 1) + mbs;
    float *hhist = cur.carve<float>(static_cast<size_t>(hh_cols * channels) + 8u, kL1CacheLineBytes);

    if (m != nullptr) {
        m->cond_q = cq;
        m->head_sum = hsum;
        m->head_out = hout;
        m->full_lin_q = flin;
        m->full_a_q = fa;
        for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
            m->lite_lin_q[c] = llin[c];
            m->lite_a_q[c] = la[c];
        }
        m->head_history_cols = hh_cols;
        m->head_history = hhist;
        m->rt.head_write_pos = kHeadKernelSize - 1;
    }
}

static void layout_layer_histories(ArenaCursor &cur, int channels, int mbs, int li_begin, int li_end,
                                   nam_riscv_model *m)
{
    for (int li = li_begin; li < li_end; ++li) {
        const int look = (kKernelSizes[li] - 1) * kDilations[li];
        const int hcols = look + mbs;
        int16_t *p0 = nullptr;
        int16_t *p1 = nullptr;
        int16_t *p2 = nullptr;
        if (channels == NAM_RISCV_CHANNELS_FULL) {
            p0 = cur.carve<int16_t>(static_cast<size_t>(hcols) * 8u, kL1CacheLineBytes);
        } else {
            p0 = cur.carve<int16_t>(static_cast<size_t>(hcols) + 8u, kL1CacheLineBytes);
            p1 = cur.carve<int16_t>(static_cast<size_t>(hcols) + 8u, kL1CacheLineBytes);
            p2 = cur.carve<int16_t>(static_cast<size_t>(hcols) + 8u, kL1CacheLineBytes);
        }
        if (m != nullptr) {
            auto &ql = m->layers[static_cast<size_t>(li)];
            ql.history_cols = static_cast<uint16_t>(hcols);
            ql.hist_p0 = p0;
            ql.hist_p1 = p1;
            ql.hist_p2 = p2;
            m->rt.write_pos[li] = look;
        }
    }
}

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

nam_riscv_model *nam_riscv_model::allocate_with_param_arena(int ch)
{
    if (ch != NAM_RISCV_CHANNELS_LITE && ch != NAM_RISCV_CHANNELS_FULL) {
        return nullptr;
    }

    ArenaCursor dry{};
    layout_param_tensors(dry, ch, nullptr);
    const size_t header_bytes = align_up(sizeof(nam_riscv_model), kL2CacheLineBytes);
    const size_t total_bytes = align_up(header_bytes + dry.offset, kL2CacheLineBytes);

    bool in_sram = false;
    void *raw = alloc_aligned_prefer_l2mem(kL2CacheLineBytes, total_bytes, "nam_param_arena", &in_sram);
    if (raw == nullptr) {
        return nullptr;
    }

    nam_riscv_model *m = new (raw) nam_riscv_model();
    m->param_in_sram = in_sram;
    m->param_arena_bytes = static_cast<uint32_t>(total_bytes);
    return m;
}

void nam_riscv_model::free_state_arenas()
{
    for (int i = 0; i < kMaxStateBlocks; ++i) {
        if (state_blocks[i] != nullptr) {
            heap_caps_free(state_blocks[i]);
            state_blocks[i] = nullptr;
        }
    }
    num_state_blocks = 0;
    state_arena_bytes = 0;
    state_in_sram = false;
    max_buffer_size = 0;
    cond_q = nullptr;
    full_lin_q = nullptr;
    full_a_q = nullptr;
    for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
        lite_lin_q[c] = nullptr;
        lite_a_q[c] = nullptr;
    }
    head_sum = nullptr;
    head_out = nullptr;
    head_history = nullptr;
    head_history_cols = 0;
    for (auto &ql : layers) {
        ql.hist_p0 = nullptr;
        ql.hist_p1 = nullptr;
        ql.hist_p2 = nullptr;
        ql.history_cols = 0;
    }
}

bool nam_riscv_model::init(const FloatA2Weights &fw, double sr, const nam_riscv_cal_blob_t &cblob, uint8_t *tensor_base,
                           size_t tensor_cap)
{
    channels = fw.C;
    expected_sample_rate = sr > 0.0 ? sr : 48000.0;
    cal = cblob;

    ParamWritePtrs wp{};
    ArenaCursor cur{tensor_base, 0u, tensor_cap, true};
    layout_param_tensors(cur, channels, &wp);
    if (!cur.ok || wp.head_w_ch == nullptr) {
        return false;
    }

    float Sx[kNumLayers];
    float Sz[kNumLayers];
    for (int li = 0; li < kNumLayers; ++li) {
        Sx[li] = kTargetInt16Peak / std::max(cal.mx[li], 1.0e-3f);
        Sz[li] = kTargetInt16Peak / std::max(cal.mz[li], 1.0e-3f);
    }
    bound_layer_scales(fw, Sx, Sz);

    std::memset(rechannel_scaled, 0, sizeof(rechannel_scaled));
    for (int c = 0; c < channels; ++c) {
        rechannel_scaled[c] = fw.rechannel_w[c] * Sx[0];
    }

    for (int li = 0; li < kNumLayers; ++li) {
        const auto &fl = fw.layers[li];
        auto &ql = layers[static_cast<size_t>(li)];
        ql.K = static_cast<uint16_t>(fl.K);
        ql.D = static_cast<uint16_t>(fl.D);
        ql.max_lookback = static_cast<uint16_t>(fl.max_lookback);
        ql.tap_stride_bytes = (channels == NAM_RISCV_CHANNELS_FULL)
                                  ? (fl.D * static_cast<int32_t>(8 * sizeof(int16_t)))
                                  : (fl.D * static_cast<int32_t>(sizeof(int16_t)));
        ql.inv_Sz = 1.0f / Sz[li];
        ql.conv_bias = wp.conv_bias[li];
        ql.conv_w = wp.conv_w[li];
        ql.l1x1_bias = wp.l1x1_bias[li];
        ql.l1x1_w = wp.l1x1_w[li];
        std::memset(ql.mixin_w, 0, sizeof(ql.mixin_w));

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
        const int sz = std::clamp(static_cast<int>(std::floor(std::log2(32700.0 / req_z))), 1, 30);
        ql.shift_z = static_cast<uint8_t>(sz);
        const double mul_z = static_cast<double>(Sz[li]) * static_cast<double>(1ULL << sz);

        if (channels == NAM_RISCV_CHANNELS_FULL) {
            for (size_t i = 0; i < fl.cw.size(); ++i) {
                wp.conv_w[li][i] = sat_i16(std::llround(static_cast<double>(fl.cw[i]) * (mul_z / Sx[li])));
            }
            for (int c = 0; c < NAM_RISCV_CHANNELS_FULL; ++c) {
                ql.mixin_w[c] = sat_i16(std::llround(static_cast<double>(fl.mw[c]) * (mul_z / kCondScale)));
                wp.conv_bias[li][c] = std::llround(static_cast<double>(fl.cb[c]) * mul_z) + (1LL << (sz - 1));
            }
        } else {
            for (int i_out = 0; i_out < NAM_RISCV_CHANNELS_LITE; ++i_out) {
                for (int k = 0; k < fl.K; ++k) {
                    for (int j_in = 0; j_in < NAM_RISCV_CHANNELS_LITE; ++j_in) {
                        const float w = fl.cw[static_cast<size_t>(k) * 9u + j_in * 3u + i_out];
                        wp.conv_w[li][static_cast<size_t>(i_out) * (fl.K * 3) + k * 3 + j_in] =
                            sat_i16(std::llround(static_cast<double>(w) * (mul_z / Sx[li])));
                    }
                }
                ql.mixin_w[i_out] = sat_i16(std::llround(static_cast<double>(fl.mw[i_out]) * (mul_z / kCondScale)));
                const int64_t bval = std::llround(static_cast<double>(fl.cb[i_out]) * mul_z) + (1LL << (sz - 1));
                for (int lane = 0; lane < 8; ++lane) {
                    wp.conv_bias[li][i_out * 8 + lane] = bval;
                }
            }
        }

        if (li + 1 < kNumLayers) {
            float max_lw = 1.0e-6f;
            for (int i = 0; i < channels * channels; ++i) {
                max_lw = std::max(max_lw, std::fabs(fl.lw[i]));
            }
            const double req_1x1 = std::max(static_cast<double>(max_lw) / Sz[li], 1.0 / Sx[li]) * Sx[li + 1];
            const int s1 = std::clamp(static_cast<int>(std::floor(std::log2(32700.0 / req_1x1))), 1, 30);
            ql.shift_1x1 = static_cast<uint8_t>(s1);
            const double mul_1x1 = static_cast<double>(Sx[li + 1]) * static_cast<double>(1ULL << s1);
            ql.res_scale_q = sat_i16(std::llround(mul_1x1 / Sx[li]));

            if (channels == NAM_RISCV_CHANNELS_FULL) {
                for (int i = 0; i < 64; ++i) {
                    wp.l1x1_w[li][i] = sat_i16(std::llround(static_cast<double>(fl.lw[i]) * (mul_1x1 / Sz[li])));
                }
                for (int c = 0; c < NAM_RISCV_CHANNELS_FULL; ++c) {
                    wp.l1x1_bias[li][c] = std::llround(static_cast<double>(fl.lb[c]) * mul_1x1) + (1LL << (s1 - 1));
                }
            } else {
                for (int c_out = 0; c_out < NAM_RISCV_CHANNELS_LITE; ++c_out) {
                    for (int j_in = 0; j_in < NAM_RISCV_CHANNELS_LITE; ++j_in) {
                        const float w = fl.lw[j_in * 3 + c_out];
                        wp.l1x1_w[li][c_out * 3 + j_in] =
                            sat_i16(std::llround(static_cast<double>(w) * (mul_1x1 / Sz[li])));
                    }
                    const int64_t bval = std::llround(static_cast<double>(fl.lb[c_out]) * mul_1x1) + (1LL << (s1 - 1));
                    for (int lane = 0; lane < 8; ++lane) {
                        wp.l1x1_bias[li][c_out * 8 + lane] = bval;
                    }
                }
            }
        }
    }

    for (int c = 0; c < channels; ++c) {
        for (int k = 0; k < kHeadKernelSize; ++k) {
            wp.head_w_ch[c * kHeadKernelSize + k] = fw.head_w[k][c];
        }
    }
    head_w_ch = wp.head_w_ch;
    head_b = fw.head_b;
    head_scale = fw.head_scale;

    if (!ensure_buffer_size(kMaxBlockFrames)) {
        return false;
    }
    apply_cached_prewarm();
    return true;
}

bool nam_riscv_model::ensure_buffer_size(int requested)
{
    if (requested > kMaxAllowedBufferFrames) {
        return false;
    }
    const int mbs = std::max(requested, kMaxBlockFrames);
    if (mbs == max_buffer_size && head_out != nullptr) {
        return true;
    }

    free_state_arenas();

    /* Fast path: allocate all dual-core workspaces and 23 layer history rings in one 128B-aligned L2MEM slab. */
    ArenaCursor dry_single{};
    layout_workspaces_and_head(dry_single, channels, mbs, nullptr);
    layout_layer_histories(dry_single, channels, mbs, 0, kNumLayers, nullptr);
    const size_t single_bytes = align_up(dry_single.offset, kL2CacheLineBytes);

    void *single_slab = try_alloc_l2mem_strict(kL2CacheLineBytes, single_bytes);
    if (single_slab != nullptr) {
        state_blocks[0] = single_slab;
        num_state_blocks = 1;
        state_in_sram = true;
        state_arena_bytes = static_cast<uint32_t>(single_bytes);

        ArenaCursor cur{static_cast<uint8_t *>(single_slab), 0u, single_bytes, true};
        layout_workspaces_and_head(cur, channels, mbs, this);
        layout_layer_histories(cur, channels, mbs, 0, kNumLayers, this);
        if (!cur.ok) {
            free_state_arenas();
            return false;
        }
        max_buffer_size = mbs;
        return true;
    }

    /* Fragmentation fallback: split into 3 dilation-stack chunks (0..6, 7..15, 16..22) before any PSRAM spill. */
    static constexpr int kStackRanges[3][2] = {{0, 7}, {7, 16}, {16, kNumLayers}};
    size_t chunk_bytes[3]{};
    for (int s = 0; s < 3; ++s) {
        ArenaCursor dry{};
        if (s == 0) {
            layout_workspaces_and_head(dry, channels, mbs, nullptr);
        }
        layout_layer_histories(dry, channels, mbs, kStackRanges[s][0], kStackRanges[s][1], nullptr);
        chunk_bytes[s] = align_up(dry.offset, kL2CacheLineBytes);
    }

    bool all_sram = true;
    size_t total_alloc = 0;
    for (int s = 0; s < 3; ++s) {
        bool chunk_sram = false;
        void *blk = alloc_aligned_prefer_l2mem(kL2CacheLineBytes, chunk_bytes[s], "nam_state_arena", &chunk_sram);
        if (blk == nullptr) {
            free_state_arenas();
            return false;
        }
        state_blocks[s] = blk;
        num_state_blocks = static_cast<uint8_t>(s + 1);
        all_sram = all_sram && chunk_sram;
        total_alloc += chunk_bytes[s];

        ArenaCursor cur{static_cast<uint8_t *>(blk), 0u, chunk_bytes[s], true};
        if (s == 0) {
            layout_workspaces_and_head(cur, channels, mbs, this);
        }
        layout_layer_histories(cur, channels, mbs, kStackRanges[s][0], kStackRanges[s][1], this);
        if (!cur.ok) {
            free_state_arenas();
            return false;
        }
    }

    state_in_sram = all_sram;
    state_arena_bytes = static_cast<uint32_t>(total_alloc);
    max_buffer_size = mbs;
    return true;
}

void nam_riscv_model::apply_cached_prewarm()
{
    if (channels == NAM_RISCV_CHANNELS_FULL) {
        for (int li = 0; li < kNumLayers; ++li) {
            auto &ql = layers[static_cast<size_t>(li)];
            for (int col = 0; col < static_cast<int>(ql.history_cols); ++col) {
                std::memcpy(ql.hist_p0 + static_cast<size_t>(col) * 8u, cal.prewarm_hist[li], 8u * sizeof(int16_t));
            }
            rt.write_pos[li] = static_cast<int>(ql.max_lookback);
        }
    } else {
        for (int li = 0; li < kNumLayers; ++li) {
            auto &ql = layers[static_cast<size_t>(li)];
            int16_t *const planes[3] = {ql.hist_p0, ql.hist_p1, ql.hist_p2};
            for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
                const int16_t v = cal.prewarm_hist[li][c];
                int16_t *dst = planes[c];
                for (int col = 0; col < static_cast<int>(ql.history_cols); ++col) {
                    dst[col] = v;
                }
            }
            rt.write_pos[li] = static_cast<int>(ql.max_lookback);
        }
    }

    for (int col = 0; col < head_history_cols; ++col) {
        std::memcpy(head_history + static_cast<size_t>(col) * static_cast<size_t>(channels), cal.prewarm_head,
                    static_cast<size_t>(channels) * sizeof(float));
    }
    rt.head_write_pos = kHeadKernelSize - 1;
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
            int64_t qacc = l1x1_bias_rep[c_out * 8] + static_cast<int64_t>(lin_ref[c_out][f]) * res_scale_q;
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

/* Verify contiguous parameter arena bounds, 64B/128B cache-line alignment, dual-core frame-32 split
 * isolation, and register-blocked IRAM head slice accuracy across both 8ch and 3ch instances. */
static bool run_self_test_arena_and_head(int ch)
{
    const uint32_t wc = nam_riscv_detail::expected_a2_weight_count(ch);
    std::vector<float> weights(wc, 0.0f);
    uint32_t rng = (ch == NAM_RISCV_CHANNELS_FULL) ? 0x243F6A88u : 0x85A308D3u;
    for (uint32_t i = 0; i < wc; ++i) {
        rng = rng * 1664525u + 1013904223u;
        const int32_t centered = static_cast<int32_t>((rng >> 16) % 2001u) - 1000;
        weights[i] = static_cast<float>(centered) * 0.00025f;
    }

    nam_riscv_cal_blob_t cal{};
    cal.magic = NAM_RISCV_CACHE_MAGIC;
    cal.version = NAM_RISCV_CACHE_VERSION;
    cal.channels = static_cast<uint32_t>(ch);
    cal.weights_crc32 = crc32_floats(weights.data(), weights.size());
    for (int li = 0; li < kNumLayers; ++li) {
        cal.mx[li] = 2.0f;
        cal.mz[li] = 2.0f;
    }

    nam_riscv_model_t *raw = nullptr;
    if (nam_riscv_create_a2(weights.data(), weights.size(), ch, 48000.0, &cal, nullptr, nullptr, nullptr, &raw, nullptr,
                            0) != ESP_OK ||
        raw == nullptr) {
        return false;
    }
    ScopedNamModel m(raw);

    const uintptr_t p_begin = reinterpret_cast<uintptr_t>(m.get());
    const uintptr_t p_end = p_begin + m->param_arena_bytes;
    if ((p_begin % kL2CacheLineBytes) != 0u || (reinterpret_cast<uintptr_t>(&m->rt) % kL2CacheLineBytes) != 0u) {
        return false;
    }

    uintptr_t prev_tensor_addr = p_begin + sizeof(nam_riscv_model);
    for (int li = 0; li < kNumLayers; ++li) {
        const auto &ql = m->layers[static_cast<size_t>(li)];
        const uintptr_t desc_addr = reinterpret_cast<uintptr_t>(&ql);
        const uintptr_t mw_addr = reinterpret_cast<uintptr_t>(ql.mixin_w);
        const uintptr_t cb_addr = reinterpret_cast<uintptr_t>(ql.conv_bias);
        const uintptr_t cw_addr = reinterpret_cast<uintptr_t>(ql.conv_w);
        if ((desc_addr % kL1CacheLineBytes) != 0u || (mw_addr % 16u) != 0u || (cb_addr % kL1CacheLineBytes) != 0u ||
            (cw_addr % kL1CacheLineBytes) != 0u) {
            return false;
        }
        if (cb_addr < prev_tensor_addr || cw_addr <= cb_addr || cw_addr >= p_end) {
            return false;
        }
        prev_tensor_addr = cw_addr;
        if (li + 1 < kNumLayers) {
            const uintptr_t lb_addr = reinterpret_cast<uintptr_t>(ql.l1x1_bias);
            const uintptr_t lw_addr = reinterpret_cast<uintptr_t>(ql.l1x1_w);
            if ((lb_addr % kL1CacheLineBytes) != 0u || (lw_addr % kL1CacheLineBytes) != 0u ||
                lb_addr <= prev_tensor_addr || lw_addr <= lb_addr || lw_addr >= p_end) {
                return false;
            }
            prev_tensor_addr = lw_addr;
        }
    }

    const uintptr_t hw_addr = reinterpret_cast<uintptr_t>(m->head_w_ch);
    if ((hw_addr % kL2CacheLineBytes) != 0u || hw_addr <= prev_tensor_addr || hw_addr >= p_end) {
        return false;
    }

    /* Verify dual-core frame-32 split lands on exact 64B L1 cache-line boundaries. */
    if ((reinterpret_cast<uintptr_t>(m->head_sum + 32 * ch) % kL1CacheLineBytes) != 0u ||
        (reinterpret_cast<uintptr_t>(m->head_out + 32) % kL1CacheLineBytes) != 0u) {
        return false;
    }
    if (ch == NAM_RISCV_CHANNELS_FULL) {
        if ((reinterpret_cast<uintptr_t>(m->full_lin_q + 32 * 8) % kL1CacheLineBytes) != 0u ||
            (reinterpret_cast<uintptr_t>(m->full_a_q + 32 * 8) % kL1CacheLineBytes) != 0u) {
            return false;
        }
    } else {
        for (int c = 0; c < NAM_RISCV_CHANNELS_LITE; ++c) {
            if ((reinterpret_cast<uintptr_t>(m->lite_lin_q[c] + 32) % kL1CacheLineBytes) != 0u ||
                (reinterpret_cast<uintptr_t>(m->lite_a_q[c] + 32) % kL1CacheLineBytes) != 0u) {
                return false;
            }
        }
    }

    /* Populate head_history with deterministic samples and test both 64-frame and odd-tail head slices. */
    const int total_h = m->head_history_cols * ch;
    for (int i = 0; i < total_h; ++i) {
        rng = rng * 1664525u + 1013904223u;
        m->head_history[i] = (static_cast<float>((rng >> 16) % 2001u) - 1000.0f) * 0.001f;
    }
    m->rt.active_frames = 64;
    m->rt.head_write_pos = (kHeadKernelSize - 1) + 64;

    m->run_head_slice(0, 32);
    m->run_head_slice(32, 64);

    const int base = m->rt.head_write_pos - m->rt.active_frames;
    float max_head_err = 0.0f;
    for (int f = 0; f < 64; ++f) {
        double ref = static_cast<double>(m->head_b);
        const int col0 = base + f - (kHeadKernelSize - 1);
        for (int c = 0; c < ch; ++c) {
            for (int k = 0; k < kHeadKernelSize; ++k) {
                ref += static_cast<double>(m->head_w_ch[c * kHeadKernelSize + k]) *
                       static_cast<double>(m->head_history[(col0 + k) * ch + c]);
            }
        }
        const float expected = static_cast<float>(ref * static_cast<double>(m->head_scale));
        max_head_err = std::max(max_head_err, std::fabs(m->head_out[f] - expected));
    }

    /* Also exercise non-multiple-of-8 scalar tail path [3..22). */
    std::fill(m->head_out, m->head_out + 64, 0.0f);
    m->run_head_slice(3, 22);
    for (int f = 3; f < 22; ++f) {
        double ref = static_cast<double>(m->head_b);
        const int col0 = base + f - (kHeadKernelSize - 1);
        for (int c = 0; c < ch; ++c) {
            for (int k = 0; k < kHeadKernelSize; ++k) {
                ref += static_cast<double>(m->head_w_ch[c * kHeadKernelSize + k]) *
                       static_cast<double>(m->head_history[(col0 + k) * ch + c]);
            }
        }
        const float expected = static_cast<float>(ref * static_cast<double>(m->head_scale));
        max_head_err = std::max(max_head_err, std::fabs(m->head_out[f] - expected));
    }

    return max_head_err < 1.0e-5f;
}

bool nam_riscv_self_test(int *out_max_lsb_diff)
{
    const int diff8 = run_self_test_8ch();
    const int diff3 = run_self_test_3ch();
    const int max_diff = std::max(diff8, diff3);
    const bool arena_ok = run_self_test_arena_and_head(NAM_RISCV_CHANNELS_FULL) &&
                          run_self_test_arena_and_head(NAM_RISCV_CHANNELS_LITE);
    if (out_max_lsb_diff != nullptr) {
        *out_max_lsb_diff = arena_ok ? max_diff : std::max(max_diff, 999);
    }
    return (max_diff <= 1) && arena_ok;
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

    std::unique_ptr<FloatA2Weights> fw(new (std::nothrow) FloatA2Weights());
    if (!fw) {
        write_err(err_buf, err_len, "Out of memory unpacking A2 weights");
        return ESP_ERR_NO_MEM;
    }
    if (!unpack_a2_weights(weights, weight_count, channels, fw.get(), err_buf, err_len)) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint32_t crc = crc32_floats(weights, weight_count);
    nam_riscv_cal_blob_t cal{};

    auto build_arena_model = [&](const nam_riscv_cal_blob_t &cblob) -> ScopedNamModel {
        ScopedNamModel m(nam_riscv_model::allocate_with_param_arena(channels));
        if (!m) {
            return nullptr;
        }
        const size_t header_bytes = align_up(sizeof(nam_riscv_model), kL2CacheLineBytes);
        uint8_t *tensor_base = reinterpret_cast<uint8_t *>(m.get()) + header_bytes;
        const size_t tensor_cap = m->param_arena_bytes - header_bytes;
        if (!m->init(*fw, expected_sample_rate, cblob, tensor_base, tensor_cap)) {
            return nullptr;
        }
        return m;
    };

    if (cached_cal != nullptr && cached_cal->magic == NAM_RISCV_CACHE_MAGIC &&
        cached_cal->version == NAM_RISCV_CACHE_VERSION && cached_cal->channels == static_cast<uint32_t>(channels) &&
        cached_cal->weights_crc32 == crc) {
        cal = *cached_cal;
        ScopedNamModel model = build_arena_model(cal);
        if (!model) {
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
    calibrate_a2(*fw, crc, &cal, &val_sig, &val_ref, yield_fn, progress_fn);

    if (progress_fn != nullptr) {
        progress_fn(80, "Verifying PIE Xesppie accuracy");
    }

    ScopedNamModel model = build_arena_model(cal);
    if (!model) {
        write_err(err_buf, err_len, "Insufficient L2MEM/PSRAM for %dch PIE model", channels);
        return ESP_ERR_NO_MEM;
    }

    /* Temporarily bypass dual-core slice runner during worker-thread RMS validation. */
    const nam_riscv_parallel_runner_fn saved_runner = nam_riscv_detail::g_parallel_runner;
    nam_riscv_detail::g_parallel_runner = nullptr;

    double err_sq = 0.0;
    const size_t n_frames = val_sig.size();
    alignas(64) float in_blk[kMaxBlockFrames]{};
    alignas(64) float out_blk[kMaxBlockFrames]{};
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
    nam_riscv_detail::g_parallel_runner = saved_runner;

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

esp_err_t nam_riscv_inspect_buffer(const void *data, size_t size, bool is_namb, float slim_value,
                                   nam_riscv_meta_t *out_meta, char *err_buf, size_t err_len)
{
    if (err_buf != nullptr && err_len > 0) {
        err_buf[0] = '\0';
    }
    if (data == nullptr || size == 0 || out_meta == nullptr) {
        write_err(err_buf, err_len, "Invalid buffer arguments");
        return ESP_ERR_INVALID_ARG;
    }
    std::memset(out_meta, 0, sizeof(*out_meta));

    if (is_namb) {
        return nam_riscv_detail::parse_namb_buffer(static_cast<const uint8_t *>(data), size, false, nullptr, out_meta,
                                                   err_buf, err_len);
    }

    const char *cbuf = static_cast<const char *>(data);
    size_t trim = size;
    while (trim > 0 && (cbuf[trim - 1] == ' ' || cbuf[trim - 1] == '\t' || cbuf[trim - 1] == '\r' ||
                        cbuf[trim - 1] == '\n' || cbuf[trim - 1] == '\0')) {
        --trim;
    }
    if (trim == 0 || cbuf[trim - 1] != '}') {
        write_err(err_buf, err_len, "Truncated or invalid .nam JSON object");
        return ESP_FAIL;
    }
    return nam_riscv_detail::parse_nam_json_buffer(cbuf, trim, slim_value, false, nullptr, out_meta, err_buf, err_len);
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
    if (model != nullptr) {
        model->~nam_riscv_model();
        heap_caps_free(model);
    }
}
