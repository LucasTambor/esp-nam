#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UI_BACKEND_NAME_MAX  127
#define UI_BACKEND_MAX_FILES 64

#define UI_ROUTE_I2S 0
#define UI_ROUTE_USB 1

typedef struct {
    bool has_codec;
    bool has_usb_audio;
    bool has_sdcard;
    bool has_remote_load;
    bool has_noise_gate;
    bool has_cab_ir;
    bool has_tone_eq;
    int cab_ir_max_taps;
    uint32_t sample_rate_hz;
    uint32_t block_frames;
} ui_capabilities_t;

typedef struct {
    uint32_t nam_blocks;
    uint32_t nam_played;
    uint32_t missed;
    uint32_t io_errors;
    uint32_t cycles_max;
    uint32_t cycles_mean;
    uint32_t budget_cycles;
    uint32_t ir_cycles;
    uint32_t cpu_hz;
    float input_gain_db;
    float output_trim_db;
    float output_gain_db;
    float input_peak_db;
    float output_peak_db;
    float gate_threshold_db;
    float gate_release_ms;
    int gate_enabled;
    int gate_open;
    int eq_enabled;
    float eq_bass;
    float eq_mid;
    float eq_treble;
    int ir_enabled;
    int bypass;
    int output_nam;
    int cpu0_busy_pct;
    int cpu1_busy_pct;
    int i2s_available;
    int in_route_pref;
    int out_route_pref;
    int in_route_active;
    int out_route_active;
    int usb_in_ch;
    int usb_out_vol;
} ui_dsp_stats_t;

typedef struct {
    bool connected;
    bool streaming;
    bool format_supported;
    bool high_speed;
    uint8_t uac_version;
    uint8_t channels;
    uint8_t bit_resolution;
    uint8_t subframe_size;
    uint16_t vid;
    uint16_t pid;
    char product[64];
    uint32_t ring_fill_frames;
    uint32_t underruns;
    uint32_t overruns;
} ui_uac_dir_t;

typedef struct {
    ui_uac_dir_t rx;
    ui_uac_dir_t tx;
} ui_uac_status_t;

typedef struct {
    bool loaded;
    bool loading;
    bool has_error;
    bool is_slimmable;
    bool from_p4cache;
    bool pie_self_test_ok;
    int pie_self_test_diff;
    int loading_pct;
    int channels;
    float slim_value;
    float rms_error;
    char name[UI_BACKEND_NAME_MAX + 1];
    char pending_name[UI_BACKEND_NAME_MAX + 1];
    char loading_stage[64];
    char error_msg[96];
    char engine[24];
} ui_model_info_t;

typedef struct {
    bool loaded;
    bool loading;
    bool has_error;
    bool resampled;
    bool in_sram;
    bool self_test_ok;
    float self_test_max_err;
    uint32_t active_taps;
    double wav_sample_rate_hz;
    char name[UI_BACKEND_NAME_MAX + 1];
    char pending_name[UI_BACKEND_NAME_MAX + 1];
    char error_msg[96];
} ui_ir_info_t;

typedef struct {
    bool mounted;
    bool probing;
} ui_sd_status_t;

#define UI_REMOTE_LOG_LINES 5
#define UI_REMOTE_LOG_LEN   112

typedef struct {
    double internal_free_kb;
    double l2mem_dma_free_kb;
    double psram_free_mb;
} ui_heap_info_t;

typedef struct {
    bool active;
    bool transitioning;
    bool open_auth;
    bool uploading;
    bool calibrating;
    bool sd_mounted;
    int sta_count;
    int uploaded_count;
    int upload_pct;
    int cal_pct;
    int log_count;
    uint32_t upload_rx_kb;
    uint32_t upload_total_kb;
    double sd_free_mb;
    char ssid[33];
    char password[65];
    char ip_addr[20];
    char target_model[UI_BACKEND_NAME_MAX + 1];
    char target_ir[UI_BACKEND_NAME_MAX + 1];
    char upload_name[UI_BACKEND_NAME_MAX + 1];
    char cal_stage[80];
    char logs[UI_REMOTE_LOG_LINES][UI_REMOTE_LOG_LEN];
} ui_remote_status_t;

typedef char ui_file_row_t[UI_BACKEND_NAME_MAX + 1];

typedef struct {
    void *ctx;
    ui_capabilities_t caps;

    /* Monotonic microsecond clock (safe from any context). */
    int64_t (*now_us)(void *ctx);

    /* Non-blocking wakeup of the application worker from framework callbacks. */
    void (*wake_worker)(void *ctx);

    /* Non-blocking state & telemetry snapshots (called from application worker only). */
    void (*get_dsp_stats)(void *ctx, ui_dsp_stats_t *out);
    void (*get_uac_status)(void *ctx, ui_uac_status_t *out);
    void (*get_model_info)(void *ctx, ui_model_info_t *out);
    void (*get_ir_info)(void *ctx, ui_ir_info_t *out);
    void (*get_sd_status)(void *ctx, ui_sd_status_t *out);
    void (*get_heap_info)(void *ctx, ui_heap_info_t *out);
    void (*get_remote_status)(void *ctx, ui_remote_status_t *out);

    /* Catalog generation & non-blocking cached file copy (>=0 count, -1 SD absent, -2 scanning). */
    uint32_t (*get_model_catalog_gen)(void *ctx);
    int (*get_model_files)(void *ctx, ui_file_row_t *rows, int max_files, uint32_t *out_gen);
    uint32_t (*get_ir_catalog_gen)(void *ctx);
    int (*get_ir_files)(void *ctx, ui_file_row_t *rows, int max_files, uint32_t *out_gen);

    /* Product state mutations & async worker requests (called from application worker only). */
    void (*set_input_gain_db)(void *ctx, float db);
    void (*set_output_trim_db)(void *ctx, float db);
    void (*set_gate)(void *ctx, int enabled, float threshold_db, float release_ms);
    void (*set_eq)(void *ctx, int enabled, float bass_0_10, float mid_0_10, float treble_0_10);
    void (*set_bypass)(void *ctx, int bypass);
    void (*set_ir_enabled)(void *ctx, int enabled);
    void (*set_routes)(void *ctx, int in_route, int out_route);
    void (*set_usb_in_ch)(void *ctx, int ch_1_based);
    void (*reset_perf_stats)(void *ctx);
    void (*request_sd_refresh)(void *ctx);
    void (*request_model_load)(void *ctx, const char *name);
    void (*request_model_step)(void *ctx, int delta);
    void (*request_model_slim)(void *ctx, float slim_value);
    void (*request_ir_load)(void *ctx, const char *name);
    void (*request_ir_step)(void *ctx, int delta);
    void (*request_remote_mode)(void *ctx, bool enable);
} ui_backend_t;

#ifdef __cplusplus
}
#endif
