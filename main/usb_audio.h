#pragma once

#include "esp_err.h"
#include "uac_audio.h"

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t usb_audio_init(void);
void usb_audio_get_status(uac_audio_status_t *out);
void usb_audio_set_routing_active(bool rx_routed, bool tx_routed);
bool usb_audio_read_rx_f32(float *mono_out, size_t frames);
void usb_audio_discard_rx(void);
void usb_audio_write_tx_f32(const float *mono_in, size_t frames);
void usb_audio_set_input_channel(int ch_1_based);
void usb_audio_set_output_volume(int vol_0_100);
void usb_audio_reset_stats(void);

#ifdef __cplusplus
}
#endif
