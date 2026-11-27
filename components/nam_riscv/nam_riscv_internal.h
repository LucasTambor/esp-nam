#pragma once

#include "nam_riscv.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdarg>
#include <vector>

namespace nam_riscv_detail {

inline constexpr int kNumLayers = NAM_RISCV_NUM_LAYERS;
inline constexpr int kHeadKernelSize = NAM_RISCV_HEAD_KERNEL_SIZE;
inline constexpr float kLeakySlope = 0.01f;

inline constexpr std::array<int, kNumLayers> kKernelSizes = {
    6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 15, 15, 6, 6, 6, 6, 6, 6, 6};

inline constexpr std::array<int, kNumLayers> kDilations = {
    1, 3, 7, 17, 41, 101, 239, 1, 3, 7, 17, 41, 101, 239, 1, 13, 1, 3, 7, 17, 41, 101, 239};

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

} // namespace nam_riscv_detail
