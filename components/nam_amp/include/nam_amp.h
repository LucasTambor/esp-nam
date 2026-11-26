#pragma once

#include <stdint.h>

#include "dsp.h"

/* Plugin normalized output, level 0 dB. Adds (-18 - loudness) when the model has loudness. */
float nam_amp_output_gain_db(const nam::DSP &dsp);

/* 10^(dB/20). */
float nam_amp_db_to_linear(float db);

/* Reset DSP buffers and cooperatively prewarm in block_frames chunks outside real-time audio. */
void nam_amp_prepare(nam::DSP &dsp, double sample_rate_hz, int block_frames, void (*yield_fn)(void));

/* One stereo int16 block. Left sample is the NAM input. Both outputs carry the mono result.
 * No logging, no heap. */
int nam_amp_process(nam::DSP &dsp, const int16_t *input, int16_t *output, int frames, float input_gain_lin,
                    float output_gain_lin, uint32_t *cycles);
