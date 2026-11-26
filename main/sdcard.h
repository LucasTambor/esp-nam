#pragma once

#include "esp_err.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool mounted;
    bool probing;
    char card_name[16];
    uint64_t total_bytes;
    uint64_t free_bytes;
    uint32_t file_count;
} sdcard_status_t;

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

#ifdef __cplusplus
}
#endif
