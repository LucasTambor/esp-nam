#include "board_audio.h"

#include "bsp/esp-bsp.h"
#include "es8388_audio.h"
#include "es8388_codec.h"

/* External M5Stack Module Audio (M144, Switch S1 = Config B) wired to J1 header.
 * Uses I2S_NUM_0; onboard ES8311 (I2S_NUM_1, GPIO9..13) and PA (GPIO53) stay idle. */
static const i2s_std_gpio_config_t s_pins = {
    .mclk = GPIO_NUM_23, /* J1 Pin 7  -> M144 M-Bus Pin 22 (I2S_MCLK) */
    .bclk = GPIO_NUM_21, /* J1 Pin 11 -> M144 M-Bus Pin 24 (I2S_SCLK) */
    .ws = GPIO_NUM_22,   /* J1 Pin 12 -> M144 M-Bus Pin 21 (I2S_LRCK) */
    .dout = GPIO_NUM_32, /* J1 Pin 26 -> M144 M-Bus Pin 23 (I2S_OUT / DSDIN) */
    .din = GPIO_NUM_33,  /* J1 Pin 29 -> M144 M-Bus Pin 26 (I2S_IN / ASDOUT) */
};

esp_err_t board_audio_start(esp_codec_dev_handle_t *out)
{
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
        .adc_gain_db = 24.0f,
    };
    return es8388_audio_open(&cfg, out);
}

esp_err_t board_audio_set_hw_bypass(bool enabled)
{
    return es8388_audio_set_hw_bypass(enabled);
}

bool board_audio_get_hw_bypass(void)
{
    return es8388_audio_get_hw_bypass();
}
