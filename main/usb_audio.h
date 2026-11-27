#pragma once

#include "esp_err.h"
#include "uac_audio.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t usb_audio_init(void);
void usb_audio_get_status(uac_audio_status_t *out);

#ifdef __cplusplus
}
#endif
