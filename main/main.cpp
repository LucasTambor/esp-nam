#include "activations.h"
#include "audio_module.h"
#include "audio_task.h"
#include "board_audio.h"
#include "bsp/esp-bsp.h"
#include "console.h"
#include "dsp_settings.h"
#include "esp_codec_dev.h"
#include "esp_log.h"
#include "hmi/display_init.h"
#include "hmi/ui.h"
#include "ir_store.h"
#include "model_store.h"
#include "namb.h"
#include "nvs_flash.h"
#include "sdcard.h"
#include "usb_audio.h"
#include "version.h"

static const char *TAG = "esp-nam";

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "NAM core %d.%d.%d (ESP32-P4)", NEURAL_AMP_MODELER_DSP_VERSION_MAJOR,
             NEURAL_AMP_MODELER_DSP_VERSION_MINOR, NEURAL_AMP_MODELER_DSP_VERSION_PATCH);

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    dsp_settings_t initial = {};
    dsp_settings_init(&initial);

    ESP_ERROR_CHECK(board_audio_init_i2c());
    esp_err_t m144_err = audio_module_init(bsp_i2c_get_handle());
    if (m144_err == ESP_OK) {
        /* Disable LIN_MIC_PU_EN (0x00 = 0): disconnects Q1/Q2 3.3 kOhm AUDIO_VDD electret bias pull-up
         * while leaving TRS J1 AC-coupled via R9/C14 to ES8388 LIN1, preventing rail feedback & pickup loading. */
        m144_err = audio_module_set_mic_enabled(false);
    }
    if (m144_err == ESP_OK) {
        (void)audio_module_set_headset_mic_enabled(false);
        /* Stereo TRS plug in the TRRS jack. National mode grounds the ring the sleeve meets. */
        (void)audio_module_set_hp_omtp(true);
        ESP_LOGI(TAG, "TRS AC-coupled input active (electret bias off). Headset mic closed. TRS sleeve grounded.");

        bool inserted = false;
        const esp_err_t hp = audio_module_headphone_inserted(&inserted);
        if (hp == ESP_OK) {
            ESP_LOGI(TAG, "headphone inserted: %s", inserted ? "yes" : "no");
        } else {
            ESP_LOGW(TAG, "headphone detect failed: %s", esp_err_to_name(hp));
        }
    } else {
        audio_module_deinit();
        ESP_LOGW(TAG, "M144 controller (0x33) not detected (%s); continuing without jack controller",
                 esp_err_to_name(m144_err));
    }

    esp_codec_dev_handle_t dev = nullptr;
    const esp_err_t codec_err = board_audio_start(&dev);
    if (codec_err != ESP_OK) {
        dev = nullptr;
        ESP_LOGW(TAG, "ES8388 codec (0x10) not detected (%s); I/O falling back to USB audio",
                 esp_err_to_name(codec_err));
    }
    /* Missed deadlines are counted in stats. Keep a late DMA log off the console. */
    esp_log_level_set("i2s_common", ESP_LOG_ERROR);
    esp_log_level_set("I2S_IF", ESP_LOG_ERROR);

    /* LSTM cells read this flag. The default path calls libm tanhf per sample. */
    nam::activations::Activation::enable_fast_tanh();
    nam::namb_init();

    audio_task_start(dev, nullptr, 0.0f);
    audio_task_set_input_gain_db(initial.input_gain_db);
    audio_task_set_output_trim_db(initial.output_trim_db);
    audio_task_set_gate(initial.gate_enabled, initial.gate_threshold_db, initial.gate_release_ms);
    audio_task_set_eq(initial.eq_enabled, initial.eq_bass, initial.eq_mid, initial.eq_treble);
    audio_task_set_ir_enabled(initial.ir_enabled);
    audio_task_set_input_route(initial.in_route);
    audio_task_set_output_route(initial.out_route);
    audio_task_set_usb_input_channel(initial.usb_in_ch);
    audio_task_set_usb_output_volume(initial.usb_out_vol);
    audio_task_set_bypass(1);

    const esp_err_t usb_err = usb_audio_init();
    if (usb_err != ESP_OK) {
        ESP_LOGW(TAG, "USB Host UAC init failed: %s", esp_err_to_name(usb_err));
    }

    sdcard_init();
    model_store_set_initial_slim(initial.slim_value);
    model_store_init();
    ir_store_init();

    lv_display_t *disp = display_init();
    if (disp != nullptr) {
        ui_init(disp);
    }

    const int i2s_ms = (BOARD_AUDIO_DMA_DESC * BOARD_AUDIO_BLOCK_FRAMES * 1000) / BOARD_AUDIO_SAMPLE_RATE_HZ;
    if (dev != nullptr) {
        ESP_LOGI(TAG,
                 "Audio engine running (ES8388 online, I2S latency %d ms). Commands: audio, gain, outgain, gate, eq, "
                 "slim, bypass, hw_bypass, models, model, irs, ir, stats, sd.",
                 i2s_ms);
    } else {
        ESP_LOGI(TAG,
                 "Audio engine running (ES8388 offline, USB fallback active). Commands: audio, gain, outgain, gate, "
                 "eq, slim, bypass, hw_bypass, models, model, irs, ir, stats, sd.");
    }
    console_start();
}
