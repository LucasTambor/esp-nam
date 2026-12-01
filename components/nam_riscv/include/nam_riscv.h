#pragma once

#include "esp_err.h"
#include "soc/soc_caps.h"

#if !defined(SOC_CPU_HAS_PIE) || !SOC_CPU_HAS_PIE
#error "nam_riscv requires a RISC-V SoC with Processor Instruction Extensions (SOC_CPU_HAS_PIE)"
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NAM_RISCV_CACHE_MAGIC      0x4334504Eu /* "NP4C" */
#define NAM_RISCV_CACHE_VERSION    4u
#define NAM_RISCV_NUM_LAYERS       23
#define NAM_RISCV_HEAD_KERNEL_SIZE 16
#define NAM_RISCV_CHANNELS_LITE    3
#define NAM_RISCV_CHANNELS_FULL    8
#define NAM_RISCV_WEIGHTS_LITE     1871u
#define NAM_RISCV_WEIGHTS_FULL     12146u
#define NAM_RISCV_MAX_SUBMODELS    8

typedef struct nam_riscv_model nam_riscv_model_t;

typedef void (*nam_riscv_slice_fn)(void *ctx, int begin, int end);
typedef void (*nam_riscv_parallel_runner_fn)(nam_riscv_slice_fn slice_fn, void *ctx);
typedef void (*nam_riscv_yield_fn)(void);
typedef void (*nam_riscv_progress_fn)(int pct, const char *stage);

/* Persistable calibration + settled prewarm blob (.p4cache / .lite.p4cache, 616 bytes, little-endian). */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t channels;
    uint32_t weights_crc32;
    float rms_error;
    float mx[NAM_RISCV_NUM_LAYERS];
    float mz[NAM_RISCV_NUM_LAYERS];
    int16_t prewarm_hist[NAM_RISCV_NUM_LAYERS][NAM_RISCV_CHANNELS_FULL];
    float prewarm_head[NAM_RISCV_CHANNELS_FULL];
    uint32_t reserved;
} nam_riscv_cal_blob_t;

typedef struct {
    char architecture[40];
    int channels;
    int submodel_count;
    uint32_t weight_count;
    uint32_t total_file_weights;
    double sample_rate_hz;
    bool is_slimmable;
    bool has_loudness;
    double loudness_db;
    bool has_input_level;
    double input_level_dbu;
    bool has_output_level;
    double output_level_dbu;
    float rms_error;
} nam_riscv_meta_t;

/* Register optional dual-core 64-frame slice runner (Core 1 [0..32) + Core 0 [32..64)). */
void nam_riscv_set_parallel_runner(nam_riscv_parallel_runner_fn runner);

/* Boot-time silicon verification of both 8-channel AoS and 3-channel 8-frame SoA Xesppie kernels. */
bool nam_riscv_self_test(int *out_max_lsb_diff);

/* Lightweight inspection of a .nam or .namb file (resolves active submodel for `slim_value`) without calibrating. */
esp_err_t nam_riscv_inspect_file(const char *path, float slim_value, nam_riscv_meta_t *out_meta, char *err_buf,
                                 size_t err_len);

/* Lightweight in-RAM inspection of a .nam JSON or .namb binary buffer before writing to storage. */
esp_err_t nam_riscv_inspect_buffer(const void *data, size_t size, bool is_namb, float slim_value,
                                   nam_riscv_meta_t *out_meta, char *err_buf, size_t err_len);

/* Parse a .nam or .namb file, calibrate (or restore `cached_cal` on CRC32+channel match), and build L2MEM PIE engine. */
esp_err_t nam_riscv_load_file(const char *path, float slim_value, const nam_riscv_cal_blob_t *cached_cal,
                              nam_riscv_cal_blob_t *out_cal, nam_riscv_yield_fn yield_fn,
                              nam_riscv_progress_fn progress_fn, nam_riscv_model_t **out_model,
                              nam_riscv_meta_t *out_meta, char *err_buf, size_t err_len);

/* Construct directly from unpacked A2 float weights (1,871 for 3ch A2-Lite or 12,146 for 8ch A2-Full). */
esp_err_t nam_riscv_create_a2(const float *weights, size_t weight_count, int channels, double expected_sample_rate,
                              const nam_riscv_cal_blob_t *cached_cal, nam_riscv_cal_blob_t *out_cal,
                              nam_riscv_yield_fn yield_fn, nam_riscv_progress_fn progress_fn,
                              nam_riscv_model_t **out_model, char *err_buf, size_t err_len);

/* Reset histories to settled silence prewarm state and ensure buffer capacity >= max_frames. */
void nam_riscv_reset(nam_riscv_model_t *model, double sample_rate_hz, int max_frames);

/* Restore settled silence prewarm state without reallocating. */
void nam_riscv_prewarm(nam_riscv_model_t *model);

/* Real-time mono float32 block forward pass (IRAM, zero heap allocation). */
void nam_riscv_process(nam_riscv_model_t *model, const float *input, float *output, int num_frames);

/* Metadata accessors on a live model instance. */
int nam_riscv_get_channels(const nam_riscv_model_t *model);
double nam_riscv_get_expected_sample_rate(const nam_riscv_model_t *model);
bool nam_riscv_has_loudness(const nam_riscv_model_t *model);
double nam_riscv_get_loudness(const nam_riscv_model_t *model);
void nam_riscv_set_loudness(nam_riscv_model_t *model, double loudness_db);

/* Free model and all L2MEM / PSRAM buffers. */
void nam_riscv_free(nam_riscv_model_t *model);

#ifdef __cplusplus
}
#endif
