#pragma once

#include "esp_codec_dev.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_AUDIO_SAMPLE_RATE_HZ 48000
#define BOARD_AUDIO_BLOCK_FRAMES 64
#define BOARD_AUDIO_CHANNELS 2
#define BOARD_AUDIO_BYTES_PER_SAMPLE 2
#define BOARD_AUDIO_BLOCK_BYTES \
    (BOARD_AUDIO_BLOCK_FRAMES * BOARD_AUDIO_CHANNELS * BOARD_AUDIO_BYTES_PER_SAMPLE)
#define BOARD_AUDIO_DMA_DESC 4

esp_err_t board_audio_start(esp_codec_dev_handle_t *out);

#ifdef __cplusplus
}
#endif
