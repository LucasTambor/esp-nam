#pragma once

#include "driver/i2c_master.h"
#include "esp_codec_dev.h"
#include "esp_err.h"
#include "sdkconfig.h"

#include <stdbool.h>
#include <stddef.h>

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

#if defined(CONFIG_ESP_NAM_CODEC) || defined(CONFIG_ESP_NAM_UI)
esp_err_t board_audio_init_i2c(void);
i2c_master_bus_handle_t board_audio_get_i2c_bus(void);
#else
static inline esp_err_t board_audio_init_i2c(void)
{
    return ESP_OK;
}

static inline i2c_master_bus_handle_t board_audio_get_i2c_bus(void)
{
    return NULL;
}
#endif

#ifdef CONFIG_ESP_NAM_CODEC
esp_err_t board_audio_start(esp_codec_dev_handle_t *out);
bool board_audio_is_available(void);
esp_err_t board_audio_set_hw_bypass(bool enabled);
bool board_audio_get_hw_bypass(void);
#else
static inline esp_err_t board_audio_start(esp_codec_dev_handle_t *out)
{
    if (out != NULL) {
        *out = NULL;
    }
    return ESP_ERR_NOT_SUPPORTED;
}

static inline bool board_audio_is_available(void)
{
    return false;
}

static inline esp_err_t board_audio_set_hw_bypass(bool enabled)
{
    (void)enabled;
    return ESP_ERR_NOT_SUPPORTED;
}

static inline bool board_audio_get_hw_bypass(void)
{
    return false;
}
#endif

#ifdef __cplusplus
}
#endif
