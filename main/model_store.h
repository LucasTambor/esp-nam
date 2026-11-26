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
    char name[MODEL_STORE_NAME_MAX + 1];
    char pending_name[MODEL_STORE_NAME_MAX + 1];
    char error_msg[96];
    char architecture[40];
    int channels;
    int submodel_count;
    uint32_t weight_count;
    double sample_rate_hz;
    float loudness_db;
    float output_gain_db;
    float load_ms;
    uint32_t heap_internal_free;
    uint32_t heap_spiram_free;
} model_store_info_t;

/* Start background model loader task and queue async NVS restore (`nam/model`). */
void model_store_init(void);

/* Fast non-blocking snapshot of current model state and metadata for HMI/CLI. */
void model_store_get_info(model_store_info_t *out);

/* Active model filename, or "none" when unloaded. */
const char *model_store_name(void);

/* Scan /sdcard root for sorted .nam and .namb filenames. Returns count, or -1 if SD absent. */
int model_store_scan_files(char names[][MODEL_STORE_NAME_MAX + 1], int max_files);

/* Non-blocking async load request for HMI ("none" clears the active model). */
esp_err_t model_store_request_load(const char *name);

/* Non-blocking async prev/next step (-1 or +1) across sorted /sdcard models. */
esp_err_t model_store_request_step(int delta);

/* Console `models`: print sorted .nam and .namb files on /sdcard. */
int model_store_list(void);

/* Console `model [file.nam|<index>|none]`: synchronous wrapper over background worker. */
int model_store_load(const char *name);

#ifdef __cplusplus
}
#endif
