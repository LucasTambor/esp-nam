#pragma once

#include <stdint.h>

#include "nam_riscv.h"

/* Plugin normalized output, level 0 dB. Adds (-18 - loudness) when the model has loudness. */
float nam_amp_output_gain_db(const nam_riscv_model_t *dsp);

/* 10^(dB/20). */
float nam_amp_db_to_linear(float db);

/* Reset DSP buffers and restore settled silence prewarm state outside real-time audio. */
void nam_amp_prepare(nam_riscv_model_t *dsp, double sample_rate_hz, int block_frames);

/* One normalized float32 mono block -> normalized float32 mono block (post-DSP, pre-EQ/IR/trim).
 * Preserves full >16-bit (24/32-bit USB) input dynamic range without int16 re-quantization. */
int nam_amp_process_mono_f32(nam_riscv_model_t *dsp, const float *mono_in, float *mono_out, int frames,
                             float input_gain_lin, float norm_gain_lin, uint32_t *cycles);

/* One stereo int16 block -> normalized float mono block (post-DSP, pre-EQ/IR/trim). */
int nam_amp_process_f32(nam_riscv_model_t *dsp, const int16_t *input, float *mono_out, int frames,
                        float input_gain_lin, float norm_gain_lin, uint32_t *cycles);

/* One stereo int16 block. Left sample is the NAM input. Both outputs carry the mono result.
 * No logging, no heap. */
int nam_amp_process(nam_riscv_model_t *dsp, const int16_t *input, int16_t *output, int frames, float input_gain_lin,
                    float output_gain_lin, uint32_t *cycles);
