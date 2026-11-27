#include "es8388_audio.h"

#include "audio_codec_ctrl_if.h"
#include "es8388_codec.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

#include <string.h>

static const char *TAG = "es8388_audio";

#define ES8388_I2C_DEFAULT_HZ  50000U
#define ES8388_I2C_TIMEOUT_MS  100
#define ES8388_I2C_MAX_RETRIES 4
#define ES8388_I2C_RETRY_US    1500

/* ES8388 datasheet registers for sleeve-return cancellation, output headroom, and mixer routing. */
#define ES8388_REG_DACPOWER     0x04
#define ES8388_REG_ADCCONTROL10 0x12
#define ES8388_REG_DACCONTROL6  0x1C
#define ES8388_REG_DACCONTROL16 0x26
#define ES8388_REG_DACCONTROL17 0x27
#define ES8388_REG_DACCONTROL20 0x2A
#define ES8388_REG_DACCONTROL24 0x2E
#define ES8388_REG_DACCONTROL25 0x2F
#define ES8388_REG_DACCONTROL26 0x30
#define ES8388_REG_DACCONTROL27 0x31

/* ClickFree (bit 3) + DAC_INVR (bit 4): invert ROUT1 180 deg so I_L + I_R == 0 cancels TRRS U6 sleeve return. */
#define ES8388_DAC6_INVR_CLICKFREE 0x18
/* LOUT1/ROUT1 enabled, unused LOUT2/ROUT2 powered off. */
#define ES8388_DACPOWER_LOUT1_ROUT1 0x30
/* -9 dB matched analog headphone output headroom under 3.1 V HPVDD. */
#define ES8388_OUTVOL_NEG_9DB       0x18

/* LMIXSEL[5:3] = 011 (left post-PGA), RMIXSEL[2:0] = 011 (right post-PGA). */
#define ES8388_MIXSEL_POST_PGA  0x1B
#define ES8388_MIXSEL_LIN1_RIN1 0x00
/* LD2LO/RD2RO = 0 (mute DAC), LI2LO/RI2RO = 1 (enable analog in), gain = 010 (0 dB). */
#define ES8388_MIXER_ANALOG_0DB 0x50
/* LD2LO/RD2RO = 1 (enable DAC), LI2LO/RI2RO = 0 (mute analog in), gain = 010 (0 dB). */
#define ES8388_MIXER_DAC_0DB    0x90

typedef struct {
    audio_codec_ctrl_if_t base;
    i2c_master_dev_handle_t dev_handle;
    uint8_t addr_8bit;
    bool is_open;
} hardened_i2c_ctrl_t;

static hardened_i2c_ctrl_t s_i2c_ctrl;
static const audio_codec_ctrl_if_t *s_ctrl_if = NULL;
static bool s_hw_bypass = false;

static int ctrl_open(const audio_codec_ctrl_if_t *ctrl, void *cfg, int cfg_size)
{
    (void)ctrl;
    (void)cfg;
    (void)cfg_size;
    return ESP_CODEC_DEV_OK;
}

static bool ctrl_is_open(const audio_codec_ctrl_if_t *ctrl)
{
    const hardened_i2c_ctrl_t *c = (const hardened_i2c_ctrl_t *)ctrl;
    return c != NULL && c->is_open;
}

static int ctrl_read_reg(const audio_codec_ctrl_if_t *ctrl, int reg, int reg_len, void *data, int data_len)
{
    const hardened_i2c_ctrl_t *c = (const hardened_i2c_ctrl_t *)ctrl;
    if (c == NULL || !c->is_open || data == NULL || reg_len <= 0 || reg_len > 2 || data_len <= 0) {
        return ESP_CODEC_DEV_INVALID_ARG;
    }

    uint8_t reg_buf[2] = {0};
    if (reg_len == 2) {
        reg_buf[0] = (uint8_t)((reg >> 8) & 0xFF);
        reg_buf[1] = (uint8_t)(reg & 0xFF);
    } else {
        reg_buf[0] = (uint8_t)(reg & 0xFF);
    }

    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < ES8388_I2C_MAX_RETRIES; ++attempt) {
        err = i2c_master_transmit_receive(c->dev_handle, reg_buf, (size_t)reg_len, (uint8_t *)data,
                                          (size_t)data_len, ES8388_I2C_TIMEOUT_MS);
        if (err == ESP_OK) {
            return ESP_CODEC_DEV_OK;
        }
        esp_rom_delay_us(ES8388_I2C_RETRY_US);
    }

    ESP_LOGE(TAG, "I2C read reg 0x%02x on dev 0x%02x failed after %d tries: %s", reg, c->addr_8bit,
             ES8388_I2C_MAX_RETRIES, esp_err_to_name(err));
    return ESP_CODEC_DEV_READ_FAIL;
}

static int ctrl_write_reg(const audio_codec_ctrl_if_t *ctrl, int reg, int reg_len, void *data, int data_len)
{
    const hardened_i2c_ctrl_t *c = (const hardened_i2c_ctrl_t *)ctrl;
    const int total_len = reg_len + data_len;
    if (c == NULL || !c->is_open || data == NULL || reg_len <= 0 || reg_len > 2 || data_len <= 0 || total_len > 4) {
        return ESP_CODEC_DEV_INVALID_ARG;
    }

    uint8_t write_buf[4] = {0};
    int idx = 0;
    if (reg_len == 2) {
        write_buf[idx++] = (uint8_t)((reg >> 8) & 0xFF);
        write_buf[idx++] = (uint8_t)(reg & 0xFF);
    } else {
        write_buf[idx++] = (uint8_t)(reg & 0xFF);
    }
    memcpy(&write_buf[idx], data, (size_t)data_len);

    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < ES8388_I2C_MAX_RETRIES; ++attempt) {
        err = i2c_master_transmit(c->dev_handle, write_buf, (size_t)total_len, ES8388_I2C_TIMEOUT_MS);
        if (err == ESP_OK) {
            return ESP_CODEC_DEV_OK;
        }
        esp_rom_delay_us(ES8388_I2C_RETRY_US);
    }

    ESP_LOGE(TAG, "I2C write reg 0x%02x on dev 0x%02x failed after %d tries: %s", reg, c->addr_8bit,
             ES8388_I2C_MAX_RETRIES, esp_err_to_name(err));
    return ESP_CODEC_DEV_WRITE_FAIL;
}

static int ctrl_close(const audio_codec_ctrl_if_t *ctrl)
{
    hardened_i2c_ctrl_t *c = (hardened_i2c_ctrl_t *)ctrl;
    if (c == NULL) {
        return ESP_CODEC_DEV_INVALID_ARG;
    }
    if (c->dev_handle != NULL) {
        i2c_master_bus_rm_device(c->dev_handle);
        c->dev_handle = NULL;
    }
    c->is_open = false;
    return ESP_CODEC_DEV_OK;
}

static const audio_codec_ctrl_if_t *open_hardened_i2c_ctrl(const es8388_audio_config_t *cfg)
{
    if (s_i2c_ctrl.is_open && s_i2c_ctrl.dev_handle != NULL) {
        i2c_master_bus_rm_device(s_i2c_ctrl.dev_handle);
        s_i2c_ctrl.dev_handle = NULL;
        s_i2c_ctrl.is_open = false;
    }

    const uint32_t speed_hz = cfg->i2c_speed_hz > 0 ? cfg->i2c_speed_hz : ES8388_I2C_DEFAULT_HZ;
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = (uint16_t)(cfg->codec_i2c_addr_8bit >> 1),
        .scl_speed_hz = speed_hz,
    };
    if (i2c_master_bus_add_device(cfg->i2c_bus, &dev_cfg, &s_i2c_ctrl.dev_handle) != ESP_OK) {
        return NULL;
    }

    s_i2c_ctrl.base.open = ctrl_open;
    s_i2c_ctrl.base.is_open = ctrl_is_open;
    s_i2c_ctrl.base.read_reg = ctrl_read_reg;
    s_i2c_ctrl.base.write_reg = ctrl_write_reg;
    s_i2c_ctrl.base.close = ctrl_close;
    s_i2c_ctrl.addr_8bit = cfg->codec_i2c_addr_8bit;
    s_i2c_ctrl.is_open = true;
    return &s_i2c_ctrl.base;
}

static void apply_low_drive_strength(const i2s_std_gpio_config_t *pins)
{
    const gpio_num_t out_pins[4] = {pins->mclk, pins->bclk, pins->ws, pins->dout};
    for (size_t i = 0; i < 4; ++i) {
        if (out_pins[i] >= 0) {
            /* 5 mA (~75-85 ohm) source-terminates jumper wires and damps 12.288 MHz MCLK ringing. */
            (void)gpio_set_drive_capability(out_pins[i], GPIO_DRIVE_CAP_0);
        }
    }
}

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

    /* Program ES8388 initial register map before starting 12.288 MHz MCLK. */
    const audio_codec_ctrl_if_t *ctrl_if = open_hardened_i2c_ctrl(cfg);
    if (ctrl_if == NULL) {
        return ESP_FAIL;
    }

    /* Probe ES8388 via synchronous register read before allocating I2S channels (resets I2C FSM cleanly on NACK). */
    uint8_t probe_reg = 0x00;
    uint8_t probe_val = 0x00;
    esp_err_t probe_err = ESP_ERR_NOT_FOUND;
    for (int attempt = 0; attempt < 2; ++attempt) {
        probe_err = i2c_master_transmit_receive(s_i2c_ctrl.dev_handle, &probe_reg, 1, &probe_val, 1,
                                                ES8388_I2C_TIMEOUT_MS);
        if (probe_err == ESP_OK) {
            break;
        }
        esp_rom_delay_us(ES8388_I2C_RETRY_US);
    }
    if (probe_err != ESP_OK) {
        (void)ctrl_close(ctrl_if);
        return ESP_ERR_NOT_FOUND;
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
    if (cfg->low_drive_strength) {
        apply_low_drive_strength(&cfg->pins);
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

    /* Suppress TRRS U6 (~6.5 ohm) sleeve-return positive feedback into LIN1:
     * 1. Disable ALC (0x12 = 0x00).
     * 2. Invert ROUT1 180 deg + ClickFree (0x1C = 0x18) so dual-mono I_L + I_R == 0.
     * 3. Match LOUT1/ROUT1 at -9 dB (0x2E/0x2F = 0x18) for linear headroom under 3.1 V HPVDD.
     * 4. Mute and power down unused LOUT2/ROUT2 (0x30/0x31 = 0x00, 0x04 = 0x30). */
    if (write_codec_reg(ES8388_REG_ADCCONTROL10, 0x00) != ESP_OK ||
        write_codec_reg(ES8388_REG_DACCONTROL6, ES8388_DAC6_INVR_CLICKFREE) != ESP_OK ||
        write_codec_reg(ES8388_REG_DACCONTROL24, ES8388_OUTVOL_NEG_9DB) != ESP_OK ||
        write_codec_reg(ES8388_REG_DACCONTROL25, ES8388_OUTVOL_NEG_9DB) != ESP_OK ||
        write_codec_reg(ES8388_REG_DACCONTROL26, 0x00) != ESP_OK ||
        write_codec_reg(ES8388_REG_DACCONTROL27, 0x00) != ESP_OK ||
        write_codec_reg(ES8388_REG_DACPOWER, ES8388_DACPOWER_LOUT1_ROUT1) != ESP_OK) {
        return ESP_FAIL;
    }

    const int dma_ms = (cfg->dma_desc_num * cfg->block_frames * 1000) / (int)cfg->sample_rate_hz;
    ESP_LOGI(TAG,
             "ES8388 open. 16-bit stereo. MCLK 256 fs. DAC vol %d. LOUT1/ROUT1 -9 dB (ROUT1 180 deg). PGA %.1f dB. DMA "
             "%d ms.",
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
