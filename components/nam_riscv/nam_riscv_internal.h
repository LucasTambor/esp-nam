#pragma once

#include "nam_riscv.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <vector>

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

namespace nam_riscv_detail {

inline constexpr int kNumLayers = NAM_RISCV_NUM_LAYERS;
inline constexpr int kHeadKernelSize = NAM_RISCV_HEAD_KERNEL_SIZE;
inline constexpr float kLeakySlope = 0.01f;
inline constexpr float kCondScale = 8192.0f;
inline constexpr int kMaxBlockFrames = 64;
inline constexpr size_t kL1CacheLineBytes = 64u;
inline constexpr size_t kL2CacheLineBytes = 128u;

inline constexpr std::array<int, kNumLayers> kKernelSizes = {
    6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 15, 15, 6, 6, 6, 6, 6, 6, 6};

inline constexpr std::array<int, kNumLayers> kDilations = {
    1, 3, 7, 17, 41, 101, 239, 1, 3, 7, 17, 41, 101, 239, 1, 13, 1, 3, 7, 17, 41, 101, 239};

inline constexpr size_t align_up(size_t n, size_t alignment)
{
    return (n + (alignment - 1u)) & ~(alignment - 1u);
}

inline uint32_t expected_a2_weight_count(int channels)
{
    if (channels == NAM_RISCV_CHANNELS_LITE) {
        return NAM_RISCV_WEIGHTS_LITE;
    }
    if (channels == NAM_RISCV_CHANNELS_FULL) {
        return NAM_RISCV_WEIGHTS_FULL;
    }
    return 0u;
}

inline int16_t sat_i16(int64_t v)
{
    if (v > 32767) {
        return 32767;
    }
    if (v < -32768) {
        return -32768;
    }
    return static_cast<int16_t>(v);
}

inline int16_t round_f32_to_i16(float x)
{
    int scaled = 0;
#if defined(__riscv) && defined(__riscv_flen)
    asm volatile("fcvt.w.s %0, %1, rne" : "=r"(scaled) : "f"(x));
#else
    scaled = static_cast<int>(lrintf(x));
#endif
    return sat_i16(scaled);
}

inline int16_t leaky_relu_q16(int16_t zq)
{
    const int16_t pos = std::max<int16_t>(zq, 0);
    const int16_t neg = std::min<int16_t>(zq, 0);
    const int16_t neg_s = static_cast<int16_t>((static_cast<int32_t>(neg) * 2621) >> 18);
    return sat_i16(static_cast<int32_t>(pos) + neg_s);
}

inline void write_err(char *err_buf, size_t err_len, const char *fmt, ...)
{
    if (err_buf == nullptr || err_len == 0) {
        return;
    }
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(err_buf, err_len, fmt, args);
    va_end(args);
}

/* Parse .nam JSON text buffer (WaveNet or SlimmableContainer).
 * When `load_weights` is false, skips float array conversion for fast file inspection. */
esp_err_t parse_nam_json_buffer(const char *buf, size_t len, float slim_value, bool load_weights,
                                std::vector<float> *out_weights, nam_riscv_meta_t *out_meta, char *err_buf,
                                size_t err_len);

/* Parse .namb binary buffer (v1 WaveNet A2 3ch or 8ch). */
esp_err_t parse_namb_buffer(const uint8_t *data, size_t size, bool load_weights, std::vector<float> *out_weights,
                            nam_riscv_meta_t *out_meta, char *err_buf, size_t err_len);

extern nam_riscv_parallel_runner_fn g_parallel_runner;

} // namespace nam_riscv_detail

/* Read-only per-layer descriptor packed into one exact 64-byte L1 D-Cache line on 32-bit RISC-V,
 * embedding 16-byte-aligned `mixin_w[8]` at offset +48 and zero mutable runtime fields. */
struct alignas(64) NamRiscvLayerParams {
    const int16_t *conv_w = nullptr;
    const int64_t *conv_bias = nullptr;
    const int16_t *l1x1_w = nullptr;
    const int64_t *l1x1_bias = nullptr;
    int16_t *hist_p0 = nullptr;
    int16_t *hist_p1 = nullptr;
    int16_t *hist_p2 = nullptr;
    int32_t tap_stride_bytes = 0;
    uint16_t K = 0;
    uint16_t D = 0;
    uint16_t max_lookback = 0;
    uint16_t history_cols = 0;
    uint8_t shift_z = 15;
    uint8_t shift_1x1 = 15;
    int16_t res_scale_q = 0;
    float inv_Sz = 1.0f;
    alignas(16) int16_t mixin_w[NAM_RISCV_CHANNELS_FULL]{};
};

#if __SIZEOF_POINTER__ == 4
static_assert(sizeof(NamRiscvLayerParams) == 64, "NamRiscvLayerParams must occupy one 64B L1 cache line");
static_assert(offsetof(NamRiscvLayerParams, mixin_w) == 48, "mixin_w must sit at 16B-aligned offset +48");
#endif

/* Mutable runtime ring indices and slice dispatch state isolated onto 2 dedicated 64B L1 cache lines
 * (1 x 128B L2 cache line) so Core 1 updates never invalidate read-only parameter lines on Core 0. */
struct alignas(128) NamRiscvRtState {
    int32_t write_pos[NAM_RISCV_NUM_LAYERS]{};
    int32_t head_write_pos = 0;
    int32_t active_layer = -1;
    int32_t active_frames = 0;
    uint8_t pad[24]{};
};

static_assert(sizeof(NamRiscvRtState) == 128, "NamRiscvRtState must occupy one 128B L2 cache line");

struct FloatA2Weights;

struct alignas(128) nam_riscv_model {
    static constexpr int kMaxStateBlocks = 4;

    /* Immutable header & workspace pointers (cache lines 0..1). */
    int channels = 0;
    int max_buffer_size = 0;
    int head_history_cols = 0;
    bool has_loudness = false;
    bool param_in_sram = false;
    bool state_in_sram = false;
    uint8_t num_state_blocks = 0;
    double expected_sample_rate = 48000.0;
    double loudness_db = 0.0;
    float head_b = 0.0f;
    float head_scale = 1.0f;
    uint32_t param_arena_bytes = 0;
    uint32_t state_arena_bytes = 0;
    alignas(16) float rechannel_scaled[NAM_RISCV_CHANNELS_FULL]{};

    const float *head_w_ch = nullptr; /* [channels][kHeadKernelSize], 64B-aligned per channel in param_arena */
    int16_t *cond_q = nullptr;
    int16_t *full_lin_q = nullptr;
    int16_t *full_a_q = nullptr;
    int16_t *lite_lin_q[NAM_RISCV_CHANNELS_LITE]{};
    int16_t *lite_a_q[NAM_RISCV_CHANNELS_LITE]{};
    float *head_sum = nullptr;
    float *head_out = nullptr;
    float *head_history = nullptr;
    void *state_blocks[kMaxStateBlocks]{};

    /* Isolated mutable control block (cache lines 2..3). */
    NamRiscvRtState rt{};

    /* Cache-line-exact per-layer descriptor table (23 x 64B). */
    alignas(64) std::array<NamRiscvLayerParams, NAM_RISCV_NUM_LAYERS> layers{};

    /* Cold calibration/prewarm blob touched only during load, reset, or prewarm. */
    alignas(64) nam_riscv_cal_blob_t cal{};

    static nam_riscv_model *allocate_with_param_arena(int ch);
    ~nam_riscv_model() { free_state_arenas(); }

    bool init(const FloatA2Weights &fw, double sr, const nam_riscv_cal_blob_t &cblob, uint8_t *tensor_base,
              size_t tensor_cap);
    bool ensure_buffer_size(int requested);
    void free_state_arenas();
    void apply_cached_prewarm();

    /* Real-time methods implemented in nam_riscv_rt.cpp (mapped to L2MEM via linker.lf `noflash`). */
    void ring_write(int li, int num_frames);
    void head_ring_write(int num_frames);
    static void slice_trampoline(void *ctx, int begin, int end);
    void run_full_layer_slice(int li, int begin, int end);
    void run_lite_layer_slice(int li, int begin, int end);
    void run_head_slice(int begin, int end);
    void forward_block(const float *in0, float *out0, int num_frames);
};
