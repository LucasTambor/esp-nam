#pragma once

#include "esp_err.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct web_loader web_loader_t;

typedef struct {
    void *user_ctx;
    size_t max_upload_bytes;
    uint16_t server_port;

    esp_err_t (*get_status_json)(void *ctx, char *buf, size_t cap);
    esp_err_t (*get_files_json)(void *ctx, char *buf, size_t cap);
    void (*on_upload_progress)(void *ctx, const char *filename, size_t received_bytes, size_t total_bytes);
    esp_err_t (*commit_upload)(void *ctx, const char *filename, const uint8_t *data, size_t size, bool activate,
                               char *summary_out, size_t summary_cap, char *err_out, size_t err_cap);
    esp_err_t (*select_active)(void *ctx, const char *kind, const char *filename, char *err_out, size_t err_cap);
    esp_err_t (*delete_file)(void *ctx, const char *filename, char *err_out, size_t err_cap);
    void (*request_exit)(void *ctx);
} web_loader_cfg_t;

esp_err_t web_loader_start(const web_loader_cfg_t *cfg, web_loader_t **out_loader);
void web_loader_stop(web_loader_t *loader);

#ifdef __cplusplus
}
#endif
