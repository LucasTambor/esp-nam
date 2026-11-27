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
    int eq_enabled;
    float eq_bass;
    float eq_mid;
    float eq_treble;
    int ir_enabled;
    int in_route;
    int out_route;
    int usb_in_ch;
    int usb_out_vol;
} dsp_settings_t;

/* Load persisted Gain/Gate/EQ/IR/Slim/Route settings from NVS (or defaults) and start low-priority flush worker. */
void dsp_settings_init(dsp_settings_t *out_initial);

/* Queue debounced NVS persistence (non-blocking, safe from UI/console tasks). */
void dsp_settings_UpdateInputGain(float db);
void dsp_settings_UpdateOutputTrim(float db);
void dsp_settings_UpdateGate(int enabled, float threshold_db, float release_ms);
void dsp_settings_UpdateSlim(float slim_value);
void dsp_settings_UpdateEq(int enabled, float bass_0_10, float mid_0_10, float treble_0_10);
void dsp_settings_UpdateIrEnabled(int enabled);
void dsp_settings_UpdateRoutes(int in_route, int out_route);
void dsp_settings_UpdateUsbChannel(int ch_1_based);
void dsp_settings_UpdateUsbVolume(int vol_0_100);

#ifdef __cplusplus
}
#endif
