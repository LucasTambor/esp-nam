#include "nam_amp.h"

#include "esp_cpu.h"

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
