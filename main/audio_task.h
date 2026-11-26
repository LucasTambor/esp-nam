#pragma once

#include "dsp.h"
#include "esp_codec_dev.h"

#include <stdint.h>

namespace nam_bfp
{
class A2FullS3Native;
}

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
    uint32_t overflows;
    float input_gain_db;
    float output_gain_db;
    float gate_threshold_db;
    float gate_release_ms;
    int gate_enabled;
    int gate_open;
    int bypass;
    int output_nam;
    int cpu0_busy_pct;
    int cpu1_busy_pct;
};

void audio_task_start(esp_codec_dev_handle_t dev, nam::DSP *dsp, float output_gain_db);
void audio_task_set_input_gain_db(float db);
void audio_task_set_bypass(int bypass);
/* Threshold is the open level. Close sits 6 dB lower. Release is the gain slew. */
void audio_task_set_gate(int enabled, float threshold_db, float release_ms);
void audio_task_copy_stats(audio_task_stats *out);

/* Stop submitting NAM jobs and wait until both stages are outside the engine.
 * The DAC keeps the input copy. Returns false if that wait exceeds 2 s. */
bool audio_task_hold_nam(void);

/* Publish a float-DSP model. Clears the S3 engine pointer. Call only after a successful hold,
 * or before audio_task_start. */
void audio_task_release_nam(nam::DSP *dsp, float output_gain_db);

/* Publish the persistent S3 engine. Clears the float-DSP pointer. Call only after a successful hold,
 * or before audio_task_start. */
void audio_task_release_native(nam_bfp::A2FullS3Native *engine, float output_gain_db);
