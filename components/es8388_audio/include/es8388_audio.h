#pragma once

#include "esp_codec_dev.h"
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    i2c_master_bus_handle_t i2c_bus;
    int i2c_port;
    uint8_t codec_i2c_addr_8bit;
    int i2s_port;
    i2s_std_gpio_config_t pins;
    uint32_t sample_rate_hz;
    int block_frames;
    int channels;
    int dma_desc_num;
    int dac_volume;
    float adc_gain_db;
    uint32_t i2c_speed_hz;
    bool low_drive_strength;
} es8388_audio_config_t;

esp_err_t es8388_audio_open(const es8388_audio_config_t *cfg, esp_codec_dev_handle_t *out);

/* Toggle ES8388 internal post-PGA analog mixer loopback (DACCONTROL16/17/20).
 * Call from control/console context only, never from the real-time audio loop. */
esp_err_t es8388_audio_set_hw_bypass(bool enabled);
bool es8388_audio_get_hw_bypass(void);

#ifdef __cplusplus
}
#endif
