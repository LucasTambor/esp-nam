#include "nam_amp.h"

#include <cmath>

float nam_amp_output_gain_db(const nam_riscv_model_t *dsp)
{
    float db = 0.0f;
    if (dsp != nullptr && nam_riscv_has_loudness(dsp)) {
        db += -18.0f - static_cast<float>(nam_riscv_get_loudness(dsp));
    }
    return db;
}

float nam_amp_db_to_linear(float db)
{
    return powf(10.0f, db / 20.0f);
}

void nam_amp_prepare(nam_riscv_model_t *dsp, double sample_rate_hz, int block_frames)
{
    if (dsp == nullptr) {
        return;
    }
    const int chunk = (block_frames > 0 && block_frames <= 64) ? block_frames : 64;
    nam_riscv_reset(dsp, sample_rate_hz, chunk);
}
