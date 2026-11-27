#pragma once

#include "esp_codec_dev.h"
#include "nam_riscv.h"
#include "sdkconfig.h"

#ifdef CONFIG_ESP_NAM_CAB_IR
#include "cab_ir.h"
#endif

#include <stdint.h>

struct audio_task_stats {
    uint32_t blocks;
    uint32_t nam_blocks;
    uint32_t nam_played;
    uint32_t missed;
    uint32_t io_errors;
    uint32_t cycles_max;
    uint32_t cycles_mean;
    uint32_t budget_cycles;
    uint32_t stage_a_cycles;
    uint32_t stage_b_cycles;
    uint32_t ir_cycles;
    float input_gain_db;
    float model_norm_db;
    float output_trim_db;
    float output_gain_db;
    float input_peak_db;
    float output_peak_db;
    float gate_threshold_db;
    float gate_release_ms;
    int gate_enabled;
    int gate_open;
    int eq_enabled;
    float eq_bass;
    float eq_mid;
    float eq_treble;
    int ir_enabled;
    int output_ir;
    int bypass;
    int output_nam;
    int cpu0_busy_pct;
    int cpu1_busy_pct;
    int i2s_available;
    int in_route_pref;
    int out_route_pref;
    int in_route_active;
    int out_route_active;
    int usb_in_ch;
    int usb_out_vol;
};

void audio_task_start(esp_codec_dev_handle_t dev, nam_riscv_model_t *dsp, float model_norm_db);
void audio_task_set_input_gain_db(float db);
void audio_task_set_output_trim_db(float db);
void audio_task_set_bypass(int bypass);
/* Threshold is the open level. Close sits 6 dB lower. Release is the gain slew. */
void audio_task_set_gate(int enabled, float threshold_db, float release_ms);
/* 3-band EQ: 0.0..10.0 maps linearly to -12..+12 dB (5.0 flat). */
void audio_task_set_eq(int enabled, float bass_0_10, float mid_0_10, float treble_0_10);
/* Enable or bypass the loaded Cabinet IR without unloading it. */
void audio_task_set_ir_enabled(int enabled);
/* Dynamic audio I/O routing (AUDIO_ROUTE_I2S = 0, AUDIO_ROUTE_USB = 1). */
void audio_task_set_input_route(int route);
void audio_task_set_output_route(int route);
void audio_task_set_usb_input_channel(int ch_1_based);
void audio_task_set_usb_output_volume(int vol_0_100);
void audio_task_reset_perf_stats(void);
void audio_task_copy_stats(audio_task_stats *out);

/* Stop submitting NAM/IR jobs and wait until both stages are outside the engine.
 * The DAC keeps the input copy. Returns false if that wait exceeds 2 s. */
bool audio_task_hold_nam(void);

/* Publish a DSP model with its loudness normalization gain (dB). */
void audio_task_release_nam(nam_riscv_model_t *dsp, float model_norm_db);

#ifdef CONFIG_ESP_NAM_CAB_IR
/* Atomically swap the active Cabinet IR while holding the audio engine. Returns previous pointer for freeing. */
bool audio_task_swap_cab_ir(cab_ir_t *next_ir, cab_ir_t **prev_ir_out);
#endif
