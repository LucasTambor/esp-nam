#pragma once

#include <stdint.h>

#include "dsp.h"

struct nam_amp_report {
    uint32_t blocks;
    uint32_t cycles_max;
    uint64_t cycles_sum;
};

/* Offline render. Calls nam::DSP::process in blocks. No logging, no heap. */
int nam_amp_render(nam::DSP &dsp, const float *input, float *output, int frames, int block_frames,
                   nam_amp_report *report);

/* Plugin normalized output, level 0 dB. Adds (-18 - loudness) when the model has loudness. */
float nam_amp_output_gain_db(const nam::DSP &dsp);

/* 10^(dB/20). */
float nam_amp_db_to_linear(float db);

/* One stereo int16 block. Left sample is the NAM input. Both outputs carry the mono result.
 * bypass copies the stereo block. No logging, no heap. */
int nam_amp_process(nam::DSP &dsp, const int16_t *input, int16_t *output, int frames, float input_gain_lin,
                    float output_gain_lin, bool bypass, uint32_t *cycles);
