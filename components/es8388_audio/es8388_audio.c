#include "es8388_audio.h"

#include "es8388_codec.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"

static const char *TAG = "es8388_audio";

/* ES8388 datasheet Section 6.3.16 - 6.3.20 (output mixer routing). */
#define ES8388_REG_DACCONTROL16 0x26
#define ES8388_REG_DACCONTROL17 0x27
#define ES8388_REG_DACCONTROL20 0x2A

/* LMIXSEL[5:3] = 011 (left post-PGA), RMIXSEL[2:0] = 011 (right post-PGA). */
#define ES8388_MIXSEL_POST_PGA  0x1B
#define ES8388_MIXSEL_LIN1_RIN1 0x00
/* LD2LO/RD2RO = 0 (mute DAC), LI2LO/RI2RO = 1 (enable analog in), gain = 010 (0 dB). */
#define ES8388_MIXER_ANALOG_0DB 0x50
/* LD2LO/RD2RO = 1 (enable DAC), LI2LO/RI2RO = 0 (mute analog in), gain = 010 (0 dB). */
#define ES8388_MIXER_DAC_0DB    0x90

static const audio_codec_ctrl_if_t *s_ctrl_if = NULL;
static bool s_hw_bypass = false;

static esp_err_t write_codec_reg(uint8_t reg, uint8_t val)
{
    if (s_ctrl_if == NULL || s_ctrl_if->write_reg == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return s_ctrl_if->write_reg(s_ctrl_if, reg, 1, &val, 1) == ESP_CODEC_DEV_OK ? ESP_OK : ESP_FAIL;
}

esp_err_t es8388_audio_open(const es8388_audio_config_t *cfg, esp_codec_dev_handle_t *out)
{
    if (cfg == NULL || out == NULL || cfg->i2c_bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (cfg->sample_rate_hz == 0 || cfg->block_frames <= 0 || cfg->channels <= 0 || cfg->dma_desc_num <= 0) {
        return ESP_ERR_INVALID_ARG;
    }

    i2s_chan_handle_t tx = NULL;
    i2s_chan_handle_t rx = NULL;
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(cfg->i2s_port, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = cfg->dma_desc_num;
    chan_cfg.dma_frame_num = cfg->block_frames;
    esp_err_t err = i2s_new_channel(&chan_cfg, &tx, &rx);
    if (err != ESP_OK) {
        return err;
    }

    const i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(cfg->sample_rate_hz),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = cfg->pins,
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
        .port = cfg->i2s_port,
        .rx_handle = rx,
        .tx_handle = tx,
    };
    const audio_codec_data_if_t *data_if = audio_codec_new_i2s_data(&i2s_cfg);
    if (data_if == NULL) {
        return ESP_FAIL;
    }

    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = cfg->i2c_port,
        .addr = cfg->codec_i2c_addr_8bit,
        .bus_handle = cfg->i2c_bus,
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
        .channel = (uint8_t)cfg->channels,
        .sample_rate = cfg->sample_rate_hz,
        .mclk_multiple = 256,
    };
    if (esp_codec_dev_open(dev, &fs) != ESP_CODEC_DEV_OK) {
        return ESP_FAIL;
    }
    if (esp_codec_dev_set_out_vol(dev, cfg->dac_volume) != ESP_CODEC_DEV_OK) {
        return ESP_FAIL;
    }
    if (esp_codec_dev_set_in_gain(dev, cfg->adc_gain_db) != ESP_CODEC_DEV_OK) {
        return ESP_FAIL;
    }

    s_ctrl_if = ctrl_if;
    s_hw_bypass = false;

    const int dma_ms = (cfg->dma_desc_num * cfg->block_frames * 1000) / (int)cfg->sample_rate_hz;
    ESP_LOGI(TAG, "ES8388 open. 16-bit stereo. MCLK 256 fs. DAC vol %d. PGA %.1f dB. DMA %d ms per direction.",
             cfg->dac_volume, cfg->adc_gain_db, dma_ms);
    *out = dev;
    return ESP_OK;
}

esp_err_t es8388_audio_set_hw_bypass(bool enabled)
{
    const uint8_t mixsel = enabled ? ES8388_MIXSEL_POST_PGA : ES8388_MIXSEL_LIN1_RIN1;
    const uint8_t mixer = enabled ? ES8388_MIXER_ANALOG_0DB : ES8388_MIXER_DAC_0DB;

    esp_err_t err = write_codec_reg(ES8388_REG_DACCONTROL16, mixsel);
    if (err != ESP_OK) {
        return err;
    }
    err = write_codec_reg(ES8388_REG_DACCONTROL17, mixer);
    if (err != ESP_OK) {
        return err;
    }
    err = write_codec_reg(ES8388_REG_DACCONTROL20, mixer);
    if (err != ESP_OK) {
        return err;
    }
    s_hw_bypass = enabled;
    return ESP_OK;
}

bool es8388_audio_get_hw_bypass(void)
{
    return s_hw_bypass;
}
