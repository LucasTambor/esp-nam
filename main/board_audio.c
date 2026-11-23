#include "board_audio.h"

#include "bsp/m5stack_core_s3.h"
#include "driver/i2s_std.h"
#include "es8388_codec.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"

static const char *TAG = "board_audio";

/* Audio Module Config B. Not the BSP internal AW88298 / ES7210 map. */
static const i2s_std_gpio_config_t s_pins = {
    .mclk = GPIO_NUM_7,
    .bclk = GPIO_NUM_0,
    .ws = GPIO_NUM_6,
    .dout = GPIO_NUM_13,
    .din = GPIO_NUM_14,
};

esp_err_t board_audio_start(esp_codec_dev_handle_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    i2s_chan_handle_t tx = NULL;
    i2s_chan_handle_t rx = NULL;
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = BOARD_AUDIO_DMA_DESC;
    chan_cfg.dma_frame_num = BOARD_AUDIO_BLOCK_FRAMES;
    esp_err_t err = i2s_new_channel(&chan_cfg, &tx, &rx);
    if (err != ESP_OK) {
        return err;
    }

    const i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(BOARD_AUDIO_SAMPLE_RATE_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = s_pins,
    };
    err = i2s_channel_init_std_mode(tx, &std_cfg);
    if (err != ESP_OK) {
        return err;
    }
    err = i2s_channel_init_std_mode(rx, &std_cfg);
    if (err != ESP_OK) {
        return err;
    }

    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = I2S_NUM_0,
        .rx_handle = rx,
        .tx_handle = tx,
    };
    const audio_codec_data_if_t *data_if = audio_codec_new_i2s_data(&i2s_cfg);
    if (data_if == NULL) {
        return ESP_FAIL;
    }

    /* esp_codec_dev stores the 8-bit address and shifts it to 7-bit. 0x20 -> 0x10. */
    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = BSP_I2C_NUM,
        .addr = ES8388_CODEC_DEFAULT_ADDR,
        .bus_handle = bus,
    };
    const audio_codec_ctrl_if_t *ctrl_if = audio_codec_new_i2c_ctrl(&i2c_cfg);
    if (ctrl_if == NULL) {
        return ESP_FAIL;
    }

    es8388_codec_cfg_t codec_cfg = {
        .ctrl_if = ctrl_if,
        .gpio_if = NULL,
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH,
        .master_mode = false,
        .pa_pin = -1,
    };
    const audio_codec_if_t *codec_if = es8388_codec_new(&codec_cfg);
    if (codec_if == NULL) {
        return ESP_FAIL;
    }

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN_OUT,
        .codec_if = codec_if,
        .data_if = data_if,
    };
    esp_codec_dev_handle_t dev = esp_codec_dev_new(&dev_cfg);
    if (dev == NULL) {
        return ESP_FAIL;
    }

    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = 16,
        .channel = BOARD_AUDIO_CHANNELS,
        .sample_rate = BOARD_AUDIO_SAMPLE_RATE_HZ,
        .mclk_multiple = 256,
    };
    if (esp_codec_dev_open(dev, &fs) != ESP_CODEC_DEV_OK) {
        return ESP_FAIL;
    }
    /* esp_codec_dev maps volume 0 to -96 dB and applies it on open. 100 is 0 dB. */
    if (esp_codec_dev_set_out_vol(dev, 100) != ESP_CODEC_DEV_OK) {
        return ESP_FAIL;
    }
    /* Module Audio TRS loopback uses 24 dB PGA on LIN1/RIN1. */
    if (esp_codec_dev_set_in_gain(dev, 24.0f) != ESP_CODEC_DEV_OK) {
        return ESP_FAIL;
    }

    const int dma_ms = (BOARD_AUDIO_DMA_DESC * BOARD_AUDIO_BLOCK_FRAMES * 1000) / BOARD_AUDIO_SAMPLE_RATE_HZ;
    ESP_LOGI(TAG, "ES8388 open. 16-bit stereo. MCLK 256 fs. DAC 0 dB. PGA 24 dB. DMA %d ms per direction.",
             dma_ms);
    *out = dev;
    return ESP_OK;
}
