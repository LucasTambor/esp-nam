#include "tone_eq.h"

#include "esp_ae_eq.h"
#include "esp_attr.h"

#include <math.h>
#include <stdlib.h>

#define TONE_EQ_MAX_FRAMES 64
#define TONE_EQ_Q_DEFAULT  0.707f
/* Q27 scale inside signed 32-bit PCM gives 16x (+24 dB) headroom above +/-1.0f before INT32_MAX. */
#define TONE_EQ_F32_TO_S32 134217728.0f
#define TONE_EQ_S32_TO_F32 (1.0f / 134217728.0f)

struct tone_eq {
    esp_ae_eq_handle_t handle;
    float dials[3];
};

static float clamp_dial(float dial)
{
    if (dial < 0.0f) {
        return 0.0f;
    }
    if (dial > 10.0f) {
        return 10.0f;
    }
    return dial;
}

float tone_eq_dial_to_db(float dial_0_10)
{
    return (clamp_dial(dial_0_10) - 5.0f) * 2.4f;
}

static inline int32_t clamp_s32_scaled(float x)
{
    const float scaled = x * TONE_EQ_F32_TO_S32;
    if (scaled >= 2147483520.0f) {
        return 2147483520;
    }
    if (scaled <= -2147483520.0f) {
        return -2147483520;
    }
    int32_t out = 0;
#if defined(__riscv) && defined(__riscv_flen)
    asm volatile("fcvt.w.s %0, %1, rne" : "=r"(out) : "f"(scaled));
#else
    out = (int32_t)lrintf(scaled);
#endif
    return out;
}

esp_err_t tone_eq_open(uint32_t sample_rate_hz, tone_eq_t **out)
{
    if (out == NULL || sample_rate_hz < 8000) {
        return ESP_ERR_INVALID_ARG;
    }

    tone_eq_t *eq = (tone_eq_t *)calloc(1, sizeof(tone_eq_t));
    if (eq == NULL) {
        return ESP_ERR_NO_MEM;
    }

    esp_ae_eq_filter_para_t bands[3] = {
        {
            .filter_type = ESP_AE_EQ_FILTER_LOW_SHELF,
            .fc = TONE_EQ_BASS_FC_HZ,
            .q = TONE_EQ_Q_DEFAULT,
            .gain = 0.0f,
        },
        {
            .filter_type = ESP_AE_EQ_FILTER_PEAK,
            .fc = TONE_EQ_MID_FC_HZ,
            .q = TONE_EQ_Q_DEFAULT,
            .gain = 0.0f,
        },
        {
            .filter_type = ESP_AE_EQ_FILTER_HIGH_SHELF,
            .fc = TONE_EQ_TREBLE_FC_HZ,
            .q = TONE_EQ_Q_DEFAULT,
            .gain = 0.0f,
        },
    };

    esp_ae_eq_cfg_t cfg = {
        .sample_rate = sample_rate_hz,
        .channel = 1,
        .bits_per_sample = ESP_AE_BIT32,
        .filter_num = 3,
        .para = bands,
    };

    if (esp_ae_eq_open(&cfg, &eq->handle) != ESP_AE_ERR_OK || eq->handle == NULL) {
        free(eq);
        return ESP_FAIL;
    }

    eq->dials[0] = 5.0f;
    eq->dials[1] = 5.0f;
    eq->dials[2] = 5.0f;
    *out = eq;
    return ESP_OK;
}

void tone_eq_close(tone_eq_t *eq)
{
    if (eq == NULL) {
        return;
    }
    if (eq->handle != NULL) {
        esp_ae_eq_close(eq->handle);
        eq->handle = NULL;
    }
    free(eq);
}

void tone_eq_reset(tone_eq_t *eq)
{
    if (eq != NULL && eq->handle != NULL) {
        (void)esp_ae_eq_reset(eq->handle);
    }
}

esp_err_t tone_eq_set_dials(tone_eq_t *eq, float bass_0_10, float mid_0_10, float treble_0_10)
{
    if (eq == NULL || eq->handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const float next[3] = {
        clamp_dial(bass_0_10),
        clamp_dial(mid_0_10),
        clamp_dial(treble_0_10),
    };
    const esp_ae_eq_filter_type_t types[3] = {
        ESP_AE_EQ_FILTER_LOW_SHELF,
        ESP_AE_EQ_FILTER_PEAK,
        ESP_AE_EQ_FILTER_HIGH_SHELF,
    };
    const uint32_t freqs[3] = {TONE_EQ_BASS_FC_HZ, TONE_EQ_MID_FC_HZ, TONE_EQ_TREBLE_FC_HZ};

    for (uint8_t i = 0; i < 3; ++i) {
        if (fabsf(next[i] - eq->dials[i]) < 0.01f) {
            continue;
        }
        esp_ae_eq_filter_para_t p = {
            .filter_type = types[i],
            .fc = freqs[i],
            .q = TONE_EQ_Q_DEFAULT,
            .gain = tone_eq_dial_to_db(next[i]),
        };
        if (esp_ae_eq_set_filter_para(eq->handle, i, &p) != ESP_AE_ERR_OK) {
            return ESP_FAIL;
        }
        eq->dials[i] = next[i];
    }
    return ESP_OK;
}

IRAM_ATTR void tone_eq_process_f32(tone_eq_t *eq, float *mono_samples, int frames)
{
    if (eq == NULL || eq->handle == NULL || mono_samples == NULL || frames <= 0 || frames > TONE_EQ_MAX_FRAMES) {
        return;
    }

    int32_t pcm32[TONE_EQ_MAX_FRAMES] __attribute__((aligned(16)));
    for (int i = 0; i < frames; ++i) {
        pcm32[i] = clamp_s32_scaled(mono_samples[i]);
    }

    (void)esp_ae_eq_process(eq->handle, (uint32_t)frames, (esp_ae_sample_t)pcm32, (esp_ae_sample_t)pcm32);

    for (int i = 0; i < frames; ++i) {
        mono_samples[i] = (float)pcm32[i] * TONE_EQ_S32_TO_F32;
    }
}
