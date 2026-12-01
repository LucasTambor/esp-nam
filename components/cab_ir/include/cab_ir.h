#pragma once

#include "esp_err.h"
#include "sdkconfig.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef CONFIG_ESP_NAM_CAB_IR_MAX_TAPS
#define CAB_IR_MAX_TAPS (CONFIG_ESP_NAM_CAB_IR_MAX_TAPS & ~7)
#else
#define CAB_IR_MAX_TAPS 1024
#endif

#define CAB_IR_MAX_FRAMES 64

typedef struct cab_ir cab_ir_t;

typedef void (*cab_ir_slice_fn)(void *ctx, int begin, int end);
typedef void (*cab_ir_runner_fn)(cab_ir_slice_fn slice_fn, void *ctx);

typedef struct {
    uint32_t raw_frames;
    uint32_t resampled_frames;
    uint32_t active_taps;
    uint32_t target_sample_rate_hz;
    double wav_sample_rate_hz;
    int wav_channels;
    bool resampled;
    bool used_esp_ae_rate_cvt;
    bool in_sram;
    float norm_gain_db;
} cab_ir_meta_t;

/* Register optional dual-core slice runner (Core 1 [0..32) + Core 0 [32..64)). */
void cab_ir_set_parallel_runner(cab_ir_runner_fn runner);

/* Run boot-time mathematical self-test of CAB_IR_MAX_TAPS block FIR against double reference. */
bool cab_ir_self_test(float *out_max_abs_err);

/* Decode a .wav Cabinet IR (16/24/32-bit PCM or IEEE float32), resample to target_sample_rate_hz via esp_ae_rate_cvt
 * when needed, normalize guitar passband (120..3200 Hz) to 0 dB, and place up to CAB_IR_MAX_TAPS taps in HP L2MEM. */
esp_err_t cab_ir_load_wav(const char *wav_path, uint32_t target_sample_rate_hz, cab_ir_t **out_ir,
                          cab_ir_meta_t *out_meta, char *err_buf, size_t err_buf_len);

/* Lightweight zero-allocation validation of a RIFF/WAVE buffer in memory before saving to storage. */
esp_err_t cab_ir_inspect_wav_buffer(const void *data, size_t size, cab_ir_meta_t *out_meta, char *err_buf,
                                    size_t err_buf_len);

/* Create a cab_ir_t directly from mono float taps (already at target sample rate). */
esp_err_t cab_ir_create_from_taps(const float *taps, size_t tap_count, uint32_t sample_rate_hz, bool normalize_passband,
                                  cab_ir_t **out_ir, cab_ir_meta_t *out_meta);

void cab_ir_free(cab_ir_t *ir);

/* Clear FIR delay line to silence (call on audio thread or while audio_task is held). */
void cab_ir_reset(cab_ir_t *ir);

/* Zero-latency causal block FIR convolution in-place over mono_samples[0..frames). */
void cab_ir_process_f32(cab_ir_t *ir, float *mono_samples, int frames);

#ifdef __cplusplus
}
#endif
