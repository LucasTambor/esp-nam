#pragma once

#include "esp_err.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TONE_EQ_BASS_FC_HZ   100
#define TONE_EQ_MID_FC_HZ    800
#define TONE_EQ_TREBLE_FC_HZ 3200

typedef struct tone_eq tone_eq_t;

/* Map 0.0..10.0 knob position to -12.0..+12.0 dB (5.0 = 0.0 dB flat). */
float tone_eq_dial_to_db(float dial_0_10);

/* Open a 3-band mono 32-bit esp_ae_eq instance (Bass 100 Hz LS, Mid 800 Hz Peak Q=0.707, Treble 3200 Hz HS). */
esp_err_t tone_eq_open(uint32_t sample_rate_hz, tone_eq_t **out);

void tone_eq_close(tone_eq_t *eq);

/* Clear biquad delay lines for click-free re-enable. Call on the audio thread only. */
void tone_eq_reset(tone_eq_t *eq);

/* Update 3-band dials (0.0..10.0). Call on the audio thread before tone_eq_process_f32. */
esp_err_t tone_eq_set_dials(tone_eq_t *eq, float bass_0_10, float mid_0_10, float treble_0_10);

/* Process up to 64 mono float samples in-place with +24 dB internal 32-bit biquad headroom. */
void tone_eq_process_f32(tone_eq_t *eq, float *mono_samples, int frames);

#ifdef __cplusplus
}
#endif
