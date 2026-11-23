#include "audio_module.h"
#include "board_audio.h"
#include "bsp/m5stack_core_s3.h"
#include "esp_codec_dev.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "version.h"

static const char *TAG = "esp-nam";

static void passthrough_task(void *arg)
{
    esp_codec_dev_handle_t dev = arg;
    uint8_t block[BOARD_AUDIO_BLOCK_BYTES];
    uint32_t io_errors = 0;

    while (true) {
        if (esp_codec_dev_read(dev, block, sizeof(block)) != ESP_CODEC_DEV_OK ||
            esp_codec_dev_write(dev, block, sizeof(block)) != ESP_CODEC_DEV_OK) {
            io_errors++;
            ESP_LOGW(TAG, "passthrough io error count %lu", (unsigned long)io_errors);
        }
    }
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "NAM core %d.%d.%d", NEURAL_AMP_MODELER_DSP_VERSION_MAJOR,
             NEURAL_AMP_MODELER_DSP_VERSION_MINOR, NEURAL_AMP_MODELER_DSP_VERSION_PATCH);

    ESP_ERROR_CHECK(bsp_i2c_init());
    ESP_ERROR_CHECK(audio_module_init(bsp_i2c_get_handle()));
    ESP_ERROR_CHECK(audio_module_set_mic_enabled(true));
    ESP_ERROR_CHECK(audio_module_set_headset_mic_enabled(false));
    /* Stereo TRS plug in the TRRS jack. National mode grounds the ring the sleeve meets. */
    ESP_ERROR_CHECK(audio_module_set_hp_omtp(true));
    ESP_LOGI(TAG, "TRS input mic open. Headset mic closed. Output jack grounded for a TRS plug.");

    bool inserted = false;
    const esp_err_t hp = audio_module_headphone_inserted(&inserted);
    if (hp == ESP_OK) {
        ESP_LOGI(TAG, "headphone inserted: %s", inserted ? "yes" : "no");
    } else {
        ESP_LOGW(TAG, "headphone detect failed: %s", esp_err_to_name(hp));
    }

    esp_codec_dev_handle_t dev = NULL;
    ESP_ERROR_CHECK(board_audio_start(&dev));

    const int one_way_ms =
        (BOARD_AUDIO_DMA_DESC * BOARD_AUDIO_BLOCK_FRAMES * 1000) / BOARD_AUDIO_SAMPLE_RATE_HZ;
    ESP_LOGI(TAG, "passthrough running. DMA buffering %d ms each direction, %d ms both.", one_way_ms,
             one_way_ms * 2);

    xTaskCreatePinnedToCore(passthrough_task, "audio_pass", 4096, dev, 19, NULL, 1);
}
