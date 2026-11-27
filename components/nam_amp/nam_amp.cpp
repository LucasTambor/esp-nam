#include "nam_amp.h"

#include "esp_attr.h"
#include "esp_cpu.h"
#include "dsps_mulc.h"

#include <cmath>

float nam_amp_output_gain_db(const nam::DSP &dsp)
{
    float db = 0.0f;
    if (dsp.HasLoudness()) {
        db += -18.0f - static_cast<float>(dsp.GetLoudness());
    }
    return db;
}

float nam_amp_db_to_linear(float db)
{
    return powf(10.0f, db / 20.0f);
}

void nam_amp_prepare(nam::DSP &dsp, double sample_rate_hz, int block_frames, void (*yield_fn)(void))
{
    const int chunk = (block_frames > 0 && block_frames <= 64) ? block_frames : 64;
    dsp.SetPrewarmOnReset(false);
    dsp.Reset(sample_rate_hz, chunk);

    const int total = dsp.GetPrewarmSamples();
    if (total > 0 && dsp.NumInputChannels() == 1 && dsp.NumOutputChannels() == 1) {
        alignas(16) NAM_SAMPLE zeros[64] = {};
        alignas(16) NAM_SAMPLE sink[64] = {};
        NAM_SAMPLE *in_ptr = zeros;
        NAM_SAMPLE *out_ptr = sink;
        int done = 0;
        int blk = 0;
        while (done < total) {
            dsp.process(&in_ptr, &out_ptr, chunk);
            done += chunk;
            blk++;
            if (yield_fn != nullptr && ((blk & 7) == 7)) {
                yield_fn();
            }
        }
    } else if (total > 0) {
        dsp.prewarm();
    }

    dsp.SetPrewarmOnReset(true);
}

static inline int16_t clamp_i16_fpu(float sample)
{
    if (sample > 1.0f) {
        sample = 1.0f;
    } else if (sample < -1.0f) {
        sample = -1.0f;
    }
    int scaled = 0;
#if defined(__riscv) && defined(__riscv_flen)
    asm volatile("fcvt.w.s %0, %1, rne" : "=r"(scaled) : "f"(sample * 32767.0f));
#else
    scaled = static_cast<int>(lrintf(sample * 32767.0f));
#endif
    if (scaled > 32767) {
        scaled = 32767;
    } else if (scaled < -32768) {
        scaled = -32768;
    }
    return static_cast<int16_t>(scaled);
}

IRAM_ATTR int nam_amp_process_mono_f32(nam::DSP &dsp, const float *mono_in, float *mono_out, int frames,
                                       float input_gain_lin, float norm_gain_lin, uint32_t *cycles)
{
    if (mono_in == nullptr || mono_out == nullptr || cycles == nullptr || frames <= 0 || frames > 64) {
        return -1;
    }

    alignas(16) NAM_SAMPLE in_block[64] = {};
    alignas(16) NAM_SAMPLE out_block[64] = {};

    if (dsps_mulc_f32(mono_in, in_block, frames, input_gain_lin, 1, 1) != 0) {
        for (int i = 0; i < frames; i++) {
            in_block[i] = mono_in[i] * input_gain_lin;
        }
    }

    NAM_SAMPLE *in_ptr = in_block;
    NAM_SAMPLE *out_ptr = out_block;

    const uint32_t start = esp_cpu_get_cycle_count();
    dsp.process(&in_ptr, &out_ptr, frames);
    *cycles = esp_cpu_get_cycle_count() - start;

    if (dsps_mulc_f32(out_block, mono_out, frames, norm_gain_lin, 1, 1) != 0) {
        for (int i = 0; i < frames; i++) {
            mono_out[i] = out_block[i] * norm_gain_lin;
        }
    }
    return 0;
}

IRAM_ATTR int nam_amp_process_f32(nam::DSP &dsp, const int16_t *input, float *mono_out, int frames,
                                  float input_gain_lin, float norm_gain_lin, uint32_t *cycles)
{
    if (input == nullptr || mono_out == nullptr || cycles == nullptr || frames <= 0 || frames > 64) {
        return -1;
    }

    alignas(16) float scaled[64];
    for (int i = 0; i < frames; i++) {
        scaled[i] = static_cast<float>(input[i * 2]) * (1.0f / 32768.0f);
    }
    return nam_amp_process_mono_f32(dsp, scaled, mono_out, frames, input_gain_lin, norm_gain_lin, cycles);
}

IRAM_ATTR int nam_amp_process(nam::DSP &dsp, const int16_t *input, int16_t *output, int frames, float input_gain_lin,
                              float output_gain_lin, uint32_t *cycles)
{
    if (input == nullptr || output == nullptr || cycles == nullptr || frames <= 0 || frames > 64) {
        return -1;
    }

    alignas(16) NAM_SAMPLE in_block[64] = {};
    alignas(16) NAM_SAMPLE out_block[64] = {};
    alignas(16) float scaled[64];

    for (int i = 0; i < frames; i++) {
        scaled[i] = static_cast<float>(input[i * 2]) * (1.0f / 32768.0f);
    }
    if (dsps_mulc_f32(scaled, in_block, frames, input_gain_lin, 1, 1) != 0) {
        for (int i = 0; i < frames; i++) {
            in_block[i] = scaled[i] * input_gain_lin;
        }
    }

    NAM_SAMPLE *in_ptr = in_block;
    NAM_SAMPLE *out_ptr = out_block;

    const uint32_t start = esp_cpu_get_cycle_count();
    dsp.process(&in_ptr, &out_ptr, frames);
    *cycles = esp_cpu_get_cycle_count() - start;

    if (dsps_mulc_f32(out_block, scaled, frames, output_gain_lin, 1, 1) != 0) {
        for (int i = 0; i < frames; i++) {
            scaled[i] = out_block[i] * output_gain_lin;
        }
    }
    for (int i = 0; i < frames; i++) {
        const int16_t sample = clamp_i16_fpu(scaled[i]);
        output[i * 2] = sample;
        output[i * 2 + 1] = sample;
    }
    return 0;
}
