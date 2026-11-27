#pragma once

#include "esp_err.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MODEL_STORE_NAME_MAX  127
#define MODEL_STORE_MAX_FILES 64

typedef struct {
    bool loaded;
    bool loading;
    bool has_error;
    bool has_loudness;
    bool is_slimmable;
    bool is_p4_pie;
    bool from_p4cache;
    bool pie_self_test_ok;
    int pie_self_test_diff;
    int loading_pct;
    char name[MODEL_STORE_NAME_MAX + 1];
    char pending_name[MODEL_STORE_NAME_MAX + 1];
    char loading_stage[64];
    char error_msg[96];
    char architecture[40];
    char engine[24];
    int channels;
    int submodel_count;
    uint32_t weight_count;
    double sample_rate_hz;
    float loudness_db;
    float output_gain_db;
    float slim_value;
    float rms_error;
    float load_ms;
    uint32_t heap_internal_free;
    uint32_t heap_spiram_free;
} model_store_info_t;

/* Set initial slimmable size (0.0..1.0) before model_store_init() restores NVS model. */
void model_store_set_initial_slim(float slim_value);

/* Run boot-time nam_riscv_self_test(), start background worker, and queue NVS restore (`nam/model`). */
void model_store_init(void);

/* Fast non-blocking snapshot of current model state and metadata for HMI/CLI. */
void model_store_get_info(model_store_info_t *out);

/* Active model filename, or "none" when unloaded. */
const char *model_store_name(void);

/* Scan /sdcard root for sorted .nam and .namb filenames and update RAM catalog. Returns count, or -1 if SD absent. */
int model_store_scan_files(char names[][MODEL_STORE_NAME_MAX + 1], int max_files);

/* Non-blocking copy of cached /sdcard .nam/.namb catalog: >=0 count, -1 SD absent, -2 initial scan pending. */
int model_store_get_cached_files(char names[][MODEL_STORE_NAME_MAX + 1], int max_files, uint32_t *out_gen);

/* Current catalog generation counter (increments on every scan or SD state transition). */
uint32_t model_store_get_catalog_gen(void);

/* Mark cached model catalog as SD-absent (called by sdcard worker when card is unmounted/missing). */
void model_store_mark_sd_absent(void);

/* Non-blocking async load request for HMI ("none" clears the active model). */
esp_err_t model_store_request_load(const char *name);

/* Non-blocking async prev/next step (-1 or +1) across sorted /sdcard models. */
esp_err_t model_store_request_step(int delta);

/* Non-blocking async slimmable size update (0.0 = Lite/Nano, 1.0 = Full/Standard). */
esp_err_t model_store_request_slim(float slim_value);

/* Console `slim`: synchronous slimmable size update (0.0..1.0). */
int model_store_set_slim_sync(float slim_value);

/* Console `models`: print sorted .nam and .namb files on /sdcard. */
int model_store_list(void);

/* Console `model [file.nam|<index>|none]`: synchronous wrapper over background worker. */
int model_store_load(const char *name);

#ifdef __cplusplus
}
#endif
