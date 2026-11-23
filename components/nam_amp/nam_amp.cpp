#include "nam_amp.h"

#include "esp_cpu.h"

#include <cmath>
#include <cstring>

int nam_amp_render(nam::DSP &dsp, const float *input, float *output, int frames, int block_frames,
                   nam_amp_report *report)
{
    if (input == nullptr || output == nullptr || report == nullptr || frames < 0 || block_frames <= 0 ||
        block_frames > 64) {
        return -1;
    }

    report->blocks = 0;
    report->cycles_max = 0;
    report->cycles_sum = 0;

    int done = 0;
    while (done < frames) {
        const int count = (frames - done) < block_frames ? (frames - done) : block_frames;
        NAM_SAMPLE in_block[64] = {};
        NAM_SAMPLE out_block[64] = {};
        for (int i = 0; i < count; i++) {
            in_block[i] = input[done + i];
        }
        NAM_SAMPLE *in_ptr = in_block;
        NAM_SAMPLE *out_ptr = out_block;

        const uint32_t start = esp_cpu_get_cycle_count();
        dsp.process(&in_ptr, &out_ptr, count);
        const uint32_t elapsed = esp_cpu_get_cycle_count() - start;

        for (int i = 0; i < count; i++) {
            output[done + i] = out_block[i];
        }
        if (elapsed > report->cycles_max) {
            report->cycles_max = elapsed;
        }
        report->cycles_sum += elapsed;
        report->blocks++;
        done += count;
    }
    return 0;
}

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

static int16_t clamp_i16(float sample)
{
    if (sample > 1.0f) {
        sample = 1.0f;
    }
    if (sample < -1.0f) {
        sample = -1.0f;
    }
    int scaled = static_cast<int>(lrintf(sample * 32767.0f));
    if (scaled > 32767) {
        scaled = 32767;
    }
    if (scaled < -32768) {
        scaled = -32768;
    }
    return static_cast<int16_t>(scaled);
}

int nam_amp_process(nam::DSP &dsp, const int16_t *input, int16_t *output, int frames, float input_gain_lin,
                    float output_gain_lin, bool bypass, uint32_t *cycles)
{
    if (input == nullptr || output == nullptr || cycles == nullptr || frames <= 0 || frames > 64) {
        return -1;
    }

    if (bypass) {
        const uint32_t start = esp_cpu_get_cycle_count();
        memcpy(output, input, static_cast<size_t>(frames) * 2 * sizeof(int16_t));
        *cycles = esp_cpu_get_cycle_count() - start;
        return 0;
    }

    NAM_SAMPLE in_block[64] = {};
    NAM_SAMPLE out_block[64] = {};
    for (int i = 0; i < frames; i++) {
        in_block[i] = (static_cast<float>(input[i * 2]) / 32768.0f) * input_gain_lin;
    }
    NAM_SAMPLE *in_ptr = in_block;
    NAM_SAMPLE *out_ptr = out_block;

    const uint32_t start = esp_cpu_get_cycle_count();
    dsp.process(&in_ptr, &out_ptr, frames);
    *cycles = esp_cpu_get_cycle_count() - start;

    for (int i = 0; i < frames; i++) {
        const int16_t sample = clamp_i16(out_block[i] * output_gain_lin);
        output[i * 2] = sample;
        output[i * 2 + 1] = sample;
    }
    return 0;
}
