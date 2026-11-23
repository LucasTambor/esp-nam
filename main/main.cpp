#include "audio_module.h"
#include "audio_task.h"
#include "board_audio.h"
#include "bsp/m5stack_core_s3.h"
#include "console.h"
#include "esp_codec_dev.h"
#include "esp_log.h"
#include "model_store.h"
#include "nvs_flash.h"
#include "version.h"

static const char *TAG = "esp-nam";

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "NAM core %d.%d.%d", NEURAL_AMP_MODELER_DSP_VERSION_MAJOR,
             NEURAL_AMP_MODELER_DSP_VERSION_MINOR, NEURAL_AMP_MODELER_DSP_VERSION_PATCH);

    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(bsp_i2c_init());
    float output_gain_db = 0.0f;
    const bool has_model = model_store_prepare(&output_gain_db);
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

    esp_codec_dev_handle_t dev = nullptr;
    ESP_ERROR_CHECK(board_audio_start(&dev));
    /* Missed deadlines are counted in stats. Keep a late DMA log off the console. */
    esp_log_level_set("i2s_common", ESP_LOG_ERROR);
    esp_log_level_set("I2S_IF", ESP_LOG_ERROR);

    audio_task_start(dev, model_store_dsp(), output_gain_db);
    if (!has_model) {
        audio_task_set_bypass(1);
    }
    const int dma_ms = (2 * BOARD_AUDIO_DMA_DESC * BOARD_AUDIO_BLOCK_FRAMES * 1000) / BOARD_AUDIO_SAMPLE_RATE_HZ;
    ESP_LOGI(TAG, "Live chain running. DMA %d ms both ways. A late NAM block stays off the DAC. Commands: gain, bypass, stats, models, model.",
             dma_ms);
    console_start();
}
