#include "board_audio.h"

#include "bsp/m5stack_core_s3.h"
#include "es8388_audio.h"
#include "es8388_codec.h"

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
