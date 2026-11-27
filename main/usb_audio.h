#pragma once

#include "esp_err.h"
#include "sdkconfig.h"
#include "uac_audio.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef CONFIG_ESP_NAM_USB_AUDIO

esp_err_t usb_audio_init(void);
void usb_audio_get_status(uac_audio_status_t *out);
void usb_audio_set_routing_active(bool rx_routed, bool tx_routed);
bool usb_audio_read_rx_f32(float *mono_out, size_t frames);
void usb_audio_discard_rx(void);
void usb_audio_write_tx_f32(const float *mono_in, size_t frames);
void usb_audio_set_input_channel(int ch_1_based);
void usb_audio_set_output_volume(int vol_0_100);
void usb_audio_reset_stats(void);

#else

static inline esp_err_t usb_audio_init(void)
{
    return ESP_ERR_NOT_SUPPORTED;
}

static inline void usb_audio_get_status(uac_audio_status_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
}

static inline void usb_audio_set_routing_active(bool rx_routed, bool tx_routed)
{
    (void)rx_routed;
    (void)tx_routed;
}

static inline bool usb_audio_read_rx_f32(float *mono_out, size_t frames)
{
    if (mono_out != NULL && frames > 0) {
        memset(mono_out, 0, frames * sizeof(float));
    }
    return false;
}

static inline void usb_audio_discard_rx(void) {}

static inline void usb_audio_write_tx_f32(const float *mono_in, size_t frames)
{
    (void)mono_in;
    (void)frames;
}

static inline void usb_audio_set_input_channel(int ch_1_based)
{
    (void)ch_1_based;
}

static inline void usb_audio_set_output_volume(int vol_0_100)
{
    (void)vol_0_100;
}

static inline void usb_audio_reset_stats(void) {}

#endif /* CONFIG_ESP_NAM_USB_AUDIO */

#ifdef __cplusplus
}
#endif
