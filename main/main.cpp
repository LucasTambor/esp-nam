#include "audio_module.h"
#include "audio_task.h"
#include "board_audio.h"
#include "bsp/m5stack_core_s3.h"
#include "console.h"
#include "esp_codec_dev.h"
#include "esp_log.h"
#include "get_dsp.h"
#include "nam_amp.h"
#include "nam_blob.h"
#include "version.h"

#include <exception>
#include <memory>

extern const uint8_t a2_blob_start[] asm("_binary_A2_enb_start");
extern const uint8_t a2_blob_end[] asm("_binary_A2_enb_end");

static const char *TAG = "esp-nam";
static std::unique_ptr<nam::DSP> s_dsp;

static bool load_live_model(float *output_gain_db)
{
    nam::dspData data;
    const size_t blob_len = static_cast<size_t>(a2_blob_end - a2_blob_start);
    if (!nam_blob_load(a2_blob_start, blob_len, &data)) {
        ESP_LOGE(TAG, "model A2 blob rejected");
        return false;
    }
    s_dsp = nam::get_dsp(data);
    if (!s_dsp) {
        ESP_LOGE(TAG, "model A2 get_dsp returned empty");
        return false;
    }
    s_dsp->Reset(48000.0, BOARD_AUDIO_BLOCK_FRAMES);
    *output_gain_db = nam_amp_output_gain_db(*s_dsp);
    return true;
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "NAM core %d.%d.%d", NEURAL_AMP_MODELER_DSP_VERSION_MAJOR,
             NEURAL_AMP_MODELER_DSP_VERSION_MINOR, NEURAL_AMP_MODELER_DSP_VERSION_PATCH);

    float output_gain_db = 0.0f;
    try {
        if (!load_live_model(&output_gain_db)) {
            return;
        }
    } catch (const std::exception &err) {
        ESP_LOGE(TAG, "model A2 failed: %s", err.what());
        return;
    }
    if (s_dsp->HasLoudness()) {
        ESP_LOGI(TAG, "model A2 loudness %.2f dB. Output gain %.2f dB.", s_dsp->GetLoudness(), output_gain_db);
    } else {
        ESP_LOGI(TAG, "model A2 has no loudness. Output gain 0 dB.");
    }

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

    esp_codec_dev_handle_t dev = nullptr;
    ESP_ERROR_CHECK(board_audio_start(&dev));
    /* Missed deadlines are counted in stats. Keep a late DMA log off the console. */
    esp_log_level_set("i2s_common", ESP_LOG_ERROR);
    esp_log_level_set("I2S_IF", ESP_LOG_ERROR);

    audio_task_start(dev, s_dsp.get(), output_gain_db);
    const int dma_ms = (2 * BOARD_AUDIO_DMA_DESC * BOARD_AUDIO_BLOCK_FRAMES * 1000) / BOARD_AUDIO_SAMPLE_RATE_HZ;
    ESP_LOGI(TAG, "Live chain running. DMA %d ms both ways. A late NAM block stays off the DAC. Commands: gain, bypass, stats.",
             dma_ms);
    console_start();
}
