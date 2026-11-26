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
