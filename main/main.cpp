#include "audio_module.h"
#include "board_audio.h"
#include "bsp/m5stack_core_s3.h"
#include "esp_private/esp_clk.h"
#include "esp_codec_dev.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "get_dsp.h"
#include "nam_amp.h"
#include "nam_blob.h"
#include "version.h"
#include "wav_pcm.h"

#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <vector>

extern const uint8_t a1_blob_start[] asm("_binary_wavenet_a1_standard_enb_start");
extern const uint8_t a1_blob_end[] asm("_binary_wavenet_a1_standard_enb_end");
extern const uint8_t a2_blob_start[] asm("_binary_A2_enb_start");
extern const uint8_t a2_blob_end[] asm("_binary_A2_enb_end");
extern const uint8_t input_wav_start[] asm("_binary_input_wav_start");
extern const uint8_t input_wav_end[] asm("_binary_input_wav_end");

static const char *TAG = "esp-nam";
/* The serial check uses a prefix. The first 2048 input frames are zero. */
static constexpr int kOfflineBlocks = 32;

struct task_watchdog_pause {
    bool stopped = false;

    task_watchdog_pause()
    {
        /* deinit removes the idle hook. delete() leaves that hook, and the hook
         * prints "task not found" into the sample dump. */
        const esp_err_t err = esp_task_wdt_deinit();
        stopped = err == ESP_OK;
        if (!stopped) {
            ESP_LOGW(TAG, "task watchdog stop: %s", esp_err_to_name(err));
        }
    }

    ~task_watchdog_pause()
    {
        if (!stopped) {
            return;
        }
        const esp_task_wdt_config_t config = {
            .timeout_ms = 5000,
            .idle_core_mask = (1u << 0) | (1u << 1),
            .trigger_panic = false,
        };
        const esp_err_t err = esp_task_wdt_init(&config);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "task watchdog start: %s", esp_err_to_name(err));
        }
    }
};

static void dump_samples(const float *samples, int frames)
{
    printf("DATA\n");
    for (int i = 0; i < frames; i++) {
        uint32_t bits = 0;
        memcpy(&bits, &samples[i], sizeof(bits));
        const char gap = ((i + 1) % 8 == 0 || i + 1 == frames) ? '\n' : ' ';
        printf("%08lx%c", static_cast<unsigned long>(bits), gap);
    }
    printf("END\n");
    fflush(stdout);
}

static void render_model(const char *name, const uint8_t *blob, size_t blob_len, const std::vector<float> &input)
{
    nam::dspData data;
    if (!nam_blob_load(blob, blob_len, &data)) {
        ESP_LOGE(TAG, "model %s blob rejected", name);
        return;
    }
    try {
        std::unique_ptr<nam::DSP> dsp = nam::get_dsp(data);
        if (!dsp) {
            ESP_LOGE(TAG, "model %s get_dsp returned empty", name);
            return;
        }
        dsp->Reset(48000.0, BOARD_AUDIO_BLOCK_FRAMES);
        const int full_frames = static_cast<int>(input.size());
        const int limit = kOfflineBlocks * BOARD_AUDIO_BLOCK_FRAMES;
        const int frames = full_frames < limit ? full_frames : limit;
        const int blocks = (frames + BOARD_AUDIO_BLOCK_FRAMES - 1) / BOARD_AUDIO_BLOCK_FRAMES;
        ESP_LOGI(TAG, "model %s render %d of %d frames in %d blocks", name, frames, full_frames, blocks);
        std::vector<float> output(static_cast<size_t>(frames));
        nam_amp_report report = {};
        int done = 0;
        for (int index = 1; done < frames; index++) {
            const int count =
                (frames - done) < BOARD_AUDIO_BLOCK_FRAMES ? (frames - done) : BOARD_AUDIO_BLOCK_FRAMES;
            printf("model %s block %d/%d start\n", name, index, blocks);
            fflush(stdout);
            nam_amp_report block = {};
            if (nam_amp_render(*dsp, input.data() + done, output.data() + done, count, BOARD_AUDIO_BLOCK_FRAMES,
                               &block) != 0) {
                ESP_LOGE(TAG, "model %s render rejected", name);
                return;
            }
            report.blocks += block.blocks;
            report.cycles_sum += block.cycles_sum;
            if (block.cycles_max > report.cycles_max) {
                report.cycles_max = block.cycles_max;
            }
            printf("model %s block %d/%d cycles %lu\n", name, index, blocks,
                   static_cast<unsigned long>(block.cycles_max));
            fflush(stdout);
            done += count;
        }
        const uint32_t cpu_hz = esp_clk_cpu_freq();
        const uint32_t mean = report.blocks == 0 ? 0 : static_cast<uint32_t>(report.cycles_sum / report.blocks);
        const uint32_t budget = static_cast<uint32_t>((static_cast<uint64_t>(cpu_hz) * BOARD_AUDIO_BLOCK_FRAMES) /
                                                      BOARD_AUDIO_SAMPLE_RATE_HZ);
        printf("model %s\n", name);
        printf("cpu_hz %lu\n", static_cast<unsigned long>(cpu_hz));
        printf("frames %d\n", static_cast<int>(output.size()));
        printf("blocks %lu\n", static_cast<unsigned long>(report.blocks));
        printf("cycles_max %lu\n", static_cast<unsigned long>(report.cycles_max));
        printf("cycles_mean %lu\n", static_cast<unsigned long>(mean));
        printf("budget_cycles %lu\n", static_cast<unsigned long>(budget));
        fflush(stdout);
        dump_samples(output.data(), static_cast<int>(output.size()));
        ESP_LOGI(TAG, "model %s cycles_max %lu cycles_mean %lu budget %lu", name,
                 static_cast<unsigned long>(report.cycles_max), static_cast<unsigned long>(mean),
                 static_cast<unsigned long>(budget));
    } catch (const std::exception &err) {
        ESP_LOGE(TAG, "model %s failed: %s", name, err.what());
    }
}

static void render_embedded_models(void)
{
    [[maybe_unused]] task_watchdog_pause pause;
    std::vector<float> input;
    int sample_rate = 0;
    const size_t wav_len = static_cast<size_t>(input_wav_end - input_wav_start);
    if (!wav_pcm_load(input_wav_start, wav_len, &input, &sample_rate) || sample_rate != BOARD_AUDIO_SAMPLE_RATE_HZ) {
        ESP_LOGE(TAG, "embedded input.wav rejected");
        return;
    }
    render_model("wavenet_a1_standard", a1_blob_start, static_cast<size_t>(a1_blob_end - a1_blob_start), input);
    render_model("A2", a2_blob_start, static_cast<size_t>(a2_blob_end - a2_blob_start), input);
    ESP_LOGI(TAG, "offline render done");
}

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

    render_embedded_models();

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
