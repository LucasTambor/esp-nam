#pragma once

#include "dsp.h"
#include "esp_codec_dev.h"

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
    float input_gain_db;
    float output_gain_db;
    int bypass;
    int output_nam;
    int cpu0_busy_pct;
    int cpu1_busy_pct;
};

void audio_task_start(esp_codec_dev_handle_t dev, nam::DSP *dsp, float output_gain_db);
void audio_task_set_input_gain_db(float db);
void audio_task_set_bypass(int bypass);
void audio_task_copy_stats(audio_task_stats *out);

/* Stop submitting NAM jobs and wait until nam_task is outside DSP::process.
 * The DAC keeps the input copy. Returns false if that wait exceeds 2 s. */
bool audio_task_hold_nam(void);

/* Publish a new model. Call only after a successful hold, or before audio_task_start. */
void audio_task_release_nam(nam::DSP *dsp, float output_gain_db);

/* Record 0.5 s, render it through the loaded model, and play that result four times.
 * The DAC is silent while the render runs. Returns 0 when playback finishes. */
int audio_task_hear(void);
