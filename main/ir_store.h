#pragma once

#include "esp_err.h"
#include "sdkconfig.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IR_STORE_NAME_MAX  127
#define IR_STORE_MAX_FILES 64

typedef struct {
    bool loaded;
    bool loading;
    bool has_error;
    bool resampled;
    bool used_esp_ae_rate_cvt;
    bool in_sram;
    bool self_test_ok;
    float self_test_max_err;
    char name[IR_STORE_NAME_MAX + 1];
    char pending_name[IR_STORE_NAME_MAX + 1];
    char error_msg[96];
    uint32_t raw_frames;
    uint32_t resampled_frames;
    uint32_t active_taps;
    double wav_sample_rate_hz;
    int wav_channels;
    float norm_gain_db;
    float load_ms;
} ir_store_info_t;

#ifdef CONFIG_ESP_NAM_CAB_IR

/* Run boot-time cab_ir_self_test(), start background worker, and queue NVS restore (`nam/ir`). */
void ir_store_init(void);

/* Fast non-blocking snapshot of current Cabinet IR state and metadata for HMI/CLI. */
void ir_store_get_info(ir_store_info_t *out);

/* Active IR filename, or "none" when unloaded. */
const char *ir_store_name(void);

/* Scan /sdcard root for sorted .wav filenames and update RAM catalog. Returns count, or -1 if SD absent. */
int ir_store_scan_files(char names[][IR_STORE_NAME_MAX + 1], int max_files);

/* Non-blocking copy of cached /sdcard .wav catalog: >=0 count, -1 SD absent, -2 initial scan pending. */
int ir_store_get_cached_files(char names[][IR_STORE_NAME_MAX + 1], int max_files, uint32_t *out_gen);

/* Current catalog generation counter (increments on every scan or SD state transition). */
uint32_t ir_store_get_catalog_gen(void);

/* Mark cached IR catalog as SD-absent (called by sdcard worker when card is unmounted/missing). */
void ir_store_mark_sd_absent(void);

/* Non-blocking async load request for HMI ("none" clears the active IR). */
esp_err_t ir_store_request_load(const char *name);

/* Non-blocking async prev/next step (-1 or +1) across sorted /sdcard .wav files. */
esp_err_t ir_store_request_step(int delta);

/* Console `irs`: print sorted .wav files on /sdcard. */
int ir_store_list(void);

/* Console `ir [file.wav|<index>|none]`: synchronous wrapper over background worker. */
int ir_store_load(const char *name);

#else

static inline void ir_store_init(void) {}

static inline void ir_store_get_info(ir_store_info_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        snprintf(out->name, sizeof(out->name), "disabled");
    }
}

static inline const char *ir_store_name(void)
{
    return "disabled";
}

static inline int ir_store_scan_files(char names[][IR_STORE_NAME_MAX + 1], int max_files)
{
    (void)names;
    (void)max_files;
    return -1;
}

static inline int ir_store_get_cached_files(char names[][IR_STORE_NAME_MAX + 1], int max_files, uint32_t *out_gen)
{
    (void)names;
    (void)max_files;
    if (out_gen != NULL) {
        *out_gen = 0;
    }
    return -1;
}

static inline uint32_t ir_store_get_catalog_gen(void)
{
    return 0;
}

static inline void ir_store_mark_sd_absent(void) {}

static inline esp_err_t ir_store_request_load(const char *name)
{
    (void)name;
    return ESP_ERR_NOT_SUPPORTED;
}

static inline esp_err_t ir_store_request_step(int delta)
{
    (void)delta;
    return ESP_ERR_NOT_SUPPORTED;
}

static inline int ir_store_list(void)
{
    return 1;
}

static inline int ir_store_load(const char *name)
{
    (void)name;
    return 1;
}

#endif /* CONFIG_ESP_NAM_CAB_IR */

#ifdef __cplusplus
}
#endif
