#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include <NAM/dsp.h>

#define NAM_P4_CACHE_MAGIC   0x4334504Eu /* "NP4C" */
#define NAM_P4_CACHE_VERSION 3u
#define NAM_P4_NUM_LAYERS    23
#define NAM_P4_CHANNELS      8

/* Persistable calibration + prewarm cache for 8-channel A2-Full (.p4cache, 608 bytes). */
struct NamP4CalibrationBlob {
    uint32_t magic;
    uint32_t version;
    uint32_t weights_crc32;
    float rms_error;
    float mx[NAM_P4_NUM_LAYERS];
    float mz[NAM_P4_NUM_LAYERS];
    int16_t prewarm_hist[NAM_P4_NUM_LAYERS][NAM_P4_CHANNELS];
    float prewarm_head[NAM_P4_CHANNELS];
};

typedef void (*nam_p4_slice_fn)(void *ctx, int begin, int end);
typedef void (*nam_p4_parallel_runner_fn)(nam_p4_slice_fn slice_fn, void *ctx);
typedef void (*nam_p4_yield_fn)(void);
typedef void (*nam_p4_progress_fn)(int pct, const char *stage);

/* Register optional dual-core 64-frame slice runner (Core 1 [0..32) + Core 0 [32..64)). */
void nam_p4_set_parallel_runner(nam_p4_parallel_runner_fn runner);

/* Boot-time silicon verification of p4_a2_kernels.S Xesppie MAC, shift-saturate, and LeakyReLU. */
bool nam_p4_self_test(int *out_max_lsb_diff);

/* Construct an 8-channel A2-Full DSP backed by ESP32-P4 128-bit RISC-V PIE (Xesppie) in L2MEM SRAM.
 * Uses `cached_cal` when CRC32 matches; otherwise calibrates against float A2 equations and fills `out_cal`. */
std::unique_ptr<nam::DSP> nam_p4_create_a2_full(std::vector<float> weights, double expected_sample_rate,
                                                const NamP4CalibrationBlob *cached_cal, NamP4CalibrationBlob *out_cal,
                                                nam_p4_yield_fn yield_fn, nam_p4_progress_fn progress_fn);
