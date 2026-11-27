#pragma once

#include "esp_codec_dev.h"
#include "esp_err.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_AUDIO_SAMPLE_RATE_HZ 48000
#define BOARD_AUDIO_BLOCK_FRAMES 64
#define BOARD_AUDIO_CHANNELS 2
#define BOARD_AUDIO_BYTES_PER_SAMPLE 2
#define BOARD_AUDIO_BLOCK_BYTES \
    (BOARD_AUDIO_BLOCK_FRAMES * BOARD_AUDIO_CHANNELS * BOARD_AUDIO_BYTES_PER_SAMPLE)
/* 2 descriptors = 2.67 ms I2S buffering at 64 frames / 48 kHz. Fallback 3 if USB/SPI contention. */
#define BOARD_AUDIO_DMA_DESC 2

typedef enum {
    AUDIO_ROUTE_I2S = 0,
    AUDIO_ROUTE_USB = 1,
} audio_route_t;

esp_err_t board_audio_init_i2c(void);
esp_err_t board_audio_start(esp_codec_dev_handle_t *out);
bool board_audio_is_available(void);
esp_err_t board_audio_set_hw_bypass(bool enabled);
bool board_audio_get_hw_bypass(void);

#ifdef __cplusplus
}
#endif
