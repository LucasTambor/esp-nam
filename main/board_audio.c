#include "board_audio.h"

#include "bsp/esp-bsp.h"
#include "driver/gpio.h"
#include "hal/i2c_ll.h"

#ifdef CONFIG_ESP_NAM_CODEC
#include "es8388_audio.h"
#include "es8388_codec.h"
#endif

/* Maximum 3-bit hardware glitch filter (7 * 25 ns = 175 ns at 40 MHz XTAL).
 * bsp_i2c_init() leaves glitch_ignore_cnt = 0, allowing 12.288 MHz MCLK crosstalk spikes through. */
#define BOARD_I2C_GLITCH_FILTER_CNT 7

esp_err_t board_audio_init_i2c(void)
{
    const esp_err_t err = bsp_i2c_init();
    if (err != ESP_OK) {
        return err;
    }
    /* Keep internal pull-ups active when M144's external 4.7 kOhm pull-ups are absent. */
    (void)gpio_pullup_en(BSP_I2C_SDA);
    (void)gpio_pullup_en(BSP_I2C_SCL);
    i2c_dev_t *hw = I2C_LL_GET_HW(BSP_I2C_NUM);
    i2c_ll_master_set_filter(hw, BOARD_I2C_GLITCH_FILTER_CNT);
    i2c_ll_update(hw);
    return ESP_OK;
}

i2c_master_bus_handle_t board_audio_get_i2c_bus(void)
{
    return bsp_i2c_get_handle();
}

#ifdef CONFIG_ESP_NAM_CODEC

#define BOARD_AUDIO_I2C_SPEED_HZ 50000U

/* External M5Stack Module Audio (M144, Switch S1 = Config B) wired to J1 header.
 * Uses I2S_NUM_0; onboard ES8311 (I2S_NUM_1, GPIO9..13) and PA (GPIO53) stay idle. */
static const i2s_std_gpio_config_t s_pins = {
    .mclk = GPIO_NUM_23, /* J1 Pin 7  -> M144 M-Bus Pin 22 (I2S_MCLK) */
    .bclk = GPIO_NUM_21, /* J1 Pin 11 -> M144 M-Bus Pin 24 (I2S_SCLK) */
    .ws = GPIO_NUM_22,   /* J1 Pin 12 -> M144 M-Bus Pin 21 (I2S_LRCK) */
    .dout = GPIO_NUM_32, /* J1 Pin 26 -> M144 M-Bus Pin 23 (I2S_OUT / DSDIN) */
    .din = GPIO_NUM_33,  /* J1 Pin 29 -> M144 M-Bus Pin 26 (I2S_IN / ASDOUT) */
};

static bool s_i2s_available = false;

esp_err_t board_audio_start(esp_codec_dev_handle_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *out = NULL;
    s_i2s_available = false;

    const es8388_audio_config_t cfg = {
        .i2c_bus = bsp_i2c_get_handle(),
        .i2c_port = BSP_I2C_NUM,
        /* esp_codec_dev stores the 8-bit address and shifts it to 7-bit. 0x20 -> 0x10. */
        .codec_i2c_addr_8bit = ES8388_CODEC_DEFAULT_ADDR,
        .i2s_port = I2S_NUM_0,
        .pins = s_pins,
        .sample_rate_hz = BOARD_AUDIO_SAMPLE_RATE_HZ,
        .block_frames = BOARD_AUDIO_BLOCK_FRAMES,
        .channels = BOARD_AUDIO_CHANNELS,
        .dma_desc_num = BOARD_AUDIO_DMA_DESC,
        .dac_volume = 100,
        /* Unity 0 dB input PGA avoids +24 dB loop gain and pickup clipping on LIN1. */
        .adc_gain_db = 0.0f,
        .i2c_speed_hz = BOARD_AUDIO_I2C_SPEED_HZ,
        .low_drive_strength = true,
    };
    const esp_err_t err = es8388_audio_open(&cfg, out);
    if (err == ESP_OK && *out != NULL) {
        s_i2s_available = true;
    }
    return err;
}

bool board_audio_is_available(void)
{
    return s_i2s_available;
}

esp_err_t board_audio_set_hw_bypass(bool enabled)
{
    if (!s_i2s_available) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return es8388_audio_set_hw_bypass(enabled);
}

bool board_audio_get_hw_bypass(void)
{
    return s_i2s_available && es8388_audio_get_hw_bypass();
}

#endif /* CONFIG_ESP_NAM_CODEC */
