#pragma once

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#include <stdbool.h>
#include <stddef.h>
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
    bool high_speed;
    uint8_t uac_version;
    uint8_t addr;
    uint8_t iface_num;
    uint8_t alt_setting;
    uint16_t vid;
    uint16_t pid;
    uint32_t sample_rate_hz;
    uint8_t channels;
    uint8_t bit_resolution;
    uint8_t subframe_size;
    uint32_t ring_fill_frames;
    uint32_t underruns;
    uint32_t overruns;
    char product[UAC_AUDIO_NAME_MAX + 1];
} uac_audio_stream_info_t;

typedef struct {
    bool initialized;
    uac_audio_stream_info_t rx;
    uac_audio_stream_info_t tx;
} uac_audio_status_t;

/* Initialize USB Host (OTG_HS), UAC 1.0 + UAC 2.0 class drivers, and lock-free L2MEM SPSC rings without spawning tasks. */
esp_err_t uac_audio_init(const uac_audio_config_t *cfg);

/* Blocking event and I/O pump steps to be driven by application-owned FreeRTOS tasks. */
esp_err_t uac_audio_poll_usb_host(TickType_t timeout);
esp_err_t uac_audio_poll_uac_client(TickType_t timeout);
esp_err_t uac_audio_poll_uac2_client(TickType_t timeout);
void uac_audio_process_events(void);
void uac_audio_step_rx(TickType_t timeout);
void uac_audio_step_tx(TickType_t timeout);

/* Real-time lock-free audio thread API (zero heap, zero mutexes, zero logging). */
void uac_audio_set_routing_active(bool rx_routed, bool tx_routed);
bool uac_audio_read_rx_f32(float *mono_out, size_t frames);
void uac_audio_discard_rx(void);
void uac_audio_write_tx_f32(const float *mono_in, size_t frames);

/* Runtime controls safe from any task. */
void uac_audio_set_input_channel(int ch_1_based);
void uac_audio_set_output_volume(int vol_0_100);
void uac_audio_reset_stats(void);

/* Copy lock-free/spinlock-guarded enumeration and streaming telemetry snapshot. */
void uac_audio_get_status(uac_audio_status_t *out);

#ifdef __cplusplus
}
#endif
