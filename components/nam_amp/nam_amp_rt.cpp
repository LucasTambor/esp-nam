#include "nam_amp.h"

#include "esp_cpu.h"

#include <cmath>

namespace {

inline int16_t clamp_i16_fpu(float sample)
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

} // namespace

int nam_amp_process_mono_f32(nam_riscv_model_t *dsp, const float *mono_in, float *mono_out, int frames,
                             float input_gain_lin, float norm_gain_lin, uint32_t *cycles)
{
    if (dsp == nullptr || mono_in == nullptr || mono_out == nullptr || cycles == nullptr || frames <= 0 ||
        frames > 64) {
        return -1;
    }

    alignas(64) float in_block[64];
    for (int i = 0; i < frames; ++i) {
        in_block[i] = mono_in[i] * input_gain_lin;
    }

    const uint32_t start = esp_cpu_get_cycle_count();
    nam_riscv_process(dsp, in_block, mono_out, frames);
    *cycles = esp_cpu_get_cycle_count() - start;

    float *__restrict out_p = mono_out;
    for (int i = 0; i < frames; ++i) {
        out_p[i] *= norm_gain_lin;
    }
    return 0;
}

int nam_amp_process_f32(nam_riscv_model_t *dsp, const int16_t *input, float *mono_out, int frames,
                        float input_gain_lin, float norm_gain_lin, uint32_t *cycles)
{
    if (dsp == nullptr || input == nullptr || mono_out == nullptr || cycles == nullptr || frames <= 0 ||
        frames > 64) {
        return -1;
    }

    alignas(64) float scaled[64];
    constexpr float kPcmToFloat = 1.0f / 32768.0f;
    for (int i = 0; i < frames; ++i) {
        scaled[i] = static_cast<float>(input[i * 2]) * kPcmToFloat;
    }
    return nam_amp_process_mono_f32(dsp, scaled, mono_out, frames, input_gain_lin, norm_gain_lin, cycles);
}

int nam_amp_process(nam_riscv_model_t *dsp, const int16_t *input, int16_t *output, int frames,
                    float input_gain_lin, float output_gain_lin, uint32_t *cycles)
{
    if (dsp == nullptr || input == nullptr || output == nullptr || cycles == nullptr || frames <= 0 || frames > 64) {
        return -1;
    }

    alignas(64) float in_block[64];
    alignas(64) float out_block[64];
    const float in_scale = (1.0f / 32768.0f) * input_gain_lin;

    for (int i = 0; i < frames; ++i) {
        in_block[i] = static_cast<float>(input[i * 2]) * in_scale;
    }

    const uint32_t start = esp_cpu_get_cycle_count();
    nam_riscv_process(dsp, in_block, out_block, frames);
    *cycles = esp_cpu_get_cycle_count() - start;

    for (int i = 0; i < frames; ++i) {
        const int16_t sample = clamp_i16_fpu(out_block[i] * output_gain_lin);
        output[i * 2] = sample;
        output[i * 2 + 1] = sample;
    }
    return 0;
}
