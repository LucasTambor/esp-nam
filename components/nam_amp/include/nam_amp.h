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
