#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float input_gain_db;
    float output_trim_db;
    float gate_threshold_db;
    float gate_release_ms;
    int gate_enabled;
    float slim_value;
} dsp_settings_t;

/* Load persisted Gain/Gate/Slim settings from NVS (or defaults) and start low-priority flush worker. */
void dsp_settings_init(dsp_settings_t *out_initial);

/* Queue debounced NVS persistence (non-blocking, safe from UI/console tasks). */
void dsp_settings_UpdateInputGain(float db);
void dsp_settings_UpdateOutputTrim(float db);
void dsp_settings_UpdateGate(int enabled, float threshold_db, float release_ms);
void dsp_settings_UpdateSlim(float slim_value);

#ifdef __cplusplus
}
#endif
