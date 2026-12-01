#pragma once

#include "esp_err.h"
#include "sdkconfig.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define REMOTE_LOAD_NAME_MAX  127
#define REMOTE_LOAD_LOG_LINES 5
#define REMOTE_LOAD_LOG_LEN   112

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
    char target_model[REMOTE_LOAD_NAME_MAX + 1];
    char target_ir[REMOTE_LOAD_NAME_MAX + 1];
    char upload_name[REMOTE_LOAD_NAME_MAX + 1];
    char cal_stage[80];
    char logs[REMOTE_LOAD_LOG_LINES][REMOTE_LOAD_LOG_LEN];
} remote_load_status_t;

#ifdef CONFIG_ESP_NAM_REMOTE_LOAD

/* Create idle remote_worker task (does NOT initialize Wi-Fi/SDIO at boot). */
void remote_load_init(void);

/* Fast non-blocking status + 5-line log snapshot for HMI and HTTP /api/status. */
void remote_load_get_status(remote_load_status_t *out);

/* True when Remote Load State is active or transitioning. */
bool remote_load_is_active(void);

/* Non-blocking request to enter or exit Remote Load State (safe from HMI worker or httpd). */
esp_err_t remote_load_request(bool enable);

/* Synchronous enter/exit wrapper for the `remote on|off` console command. */
int remote_load_set_sync(bool enable);

/* Print detailed Remote Load State summary and event log for `remote [status]`. */
int remote_load_console_status(void);

#else

static inline void remote_load_init(void) {}

static inline void remote_load_get_status(remote_load_status_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
}

static inline bool remote_load_is_active(void)
{
    return false;
}

static inline esp_err_t remote_load_request(bool enable)
{
    (void)enable;
    return ESP_ERR_NOT_SUPPORTED;
}

static inline int remote_load_set_sync(bool enable)
{
    (void)enable;
    return 1;
}

static inline int remote_load_console_status(void)
{
    return 1;
}

#endif /* CONFIG_ESP_NAM_REMOTE_LOAD */

#ifdef __cplusplus
}
#endif
