#pragma once

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UAC_AUDIO_NAME_MAX 63

typedef void (*uac_audio_notify_fn_t)(void *ctx);

typedef struct {
    uint32_t sample_rate_hz;
    uint32_t driver_rx_buf_bytes;
    uint32_t driver_tx_buf_bytes;
    uint32_t rx_fifo_lines;
    uint32_t nptx_fifo_lines;
    uint32_t ptx_fifo_lines;
    uac_audio_notify_fn_t event_notify_cb;
    void *event_notify_ctx;
} uac_audio_config_t;

typedef struct {
    bool connected;
    bool format_supported;
    bool streaming;
    uint8_t addr;
    uint8_t iface_num;
    uint8_t alt_setting;
    uint16_t vid;
    uint16_t pid;
    uint32_t sample_rate_hz;
    uint8_t channels;
    uint8_t bit_resolution;
    uint8_t subframe_size;
    char product[UAC_AUDIO_NAME_MAX + 1];
} uac_audio_stream_info_t;

typedef struct {
    bool initialized;
    uac_audio_stream_info_t rx;
    uac_audio_stream_info_t tx;
} uac_audio_status_t;

/* Initialize USB Host (OTG_HS) and UAC 1.0 class driver without spawning tasks. */
esp_err_t uac_audio_init(const uac_audio_config_t *cfg);

/* Blocking event steps to be driven by application-owned FreeRTOS tasks. */
esp_err_t uac_audio_poll_usb_host(TickType_t timeout);
esp_err_t uac_audio_poll_uac_client(TickType_t timeout);

/* Process queued connect/disconnect events outside uac_host_handle_events() context. */
void uac_audio_process_events(void);

/* Copy lock-free/spinlock-guarded enumeration and format snapshot. */
void uac_audio_get_status(uac_audio_status_t *out);

#ifdef __cplusplus
}
#endif
