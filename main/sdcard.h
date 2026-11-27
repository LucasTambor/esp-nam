#pragma once

#include "esp_err.h"
#include "sdkconfig.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SDCARD_MOUNT_POINT "/sdcard"

typedef struct {
    bool mounted;
    bool probing;
    char card_name[16];
    uint64_t total_bytes;
    uint64_t free_bytes;
    uint32_t file_count;
} sdcard_status_t;

#ifdef CONFIG_ESP_NAM_SDCARD

/* Start background SD worker and probe card once without blocking audio. */
void sdcard_init(void);

/* Mount /sdcard on 4-bit SDMMC Slot 0 (LDO_VO4) if not already mounted. */
esp_err_t sdcard_mount(void);

/* True when /sdcard is currently mounted. */
bool sdcard_is_mounted(void);

/* Non-blocking snapshot for UI timers. */
void sdcard_get_cached_status(sdcard_status_t *out);

/* Trigger an asynchronous mount + directory scan on the SD worker task. */
void sdcard_request_refresh(void);

/* Synchronous mount + directory printout for the `sd` console command. */
int sdcard_console_report(void);

#else

static inline void sdcard_init(void) {}

static inline esp_err_t sdcard_mount(void)
{
    return ESP_ERR_NOT_SUPPORTED;
}

static inline bool sdcard_is_mounted(void)
{
    return false;
}

static inline void sdcard_get_cached_status(sdcard_status_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
}

static inline void sdcard_request_refresh(void) {}

static inline int sdcard_console_report(void)
{
    return 1;
}

#endif /* CONFIG_ESP_NAM_SDCARD */

#ifdef __cplusplus
}
#endif
