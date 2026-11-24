#include "audio_task.h"

#include "board_audio.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_private/esp_clk.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "nam_amp.h"

#include <atomic>
#include <cstdio>
#include <cstring>

static const char *TAG = "audio_task";

static constexpr int kFrames = BOARD_AUDIO_BLOCK_FRAMES;
static constexpr int kSamples = kFrames * BOARD_AUDIO_CHANNELS;
static constexpr int kHearFrames = BOARD_AUDIO_SAMPLE_RATE_HZ / 2;
static constexpr int kHearLoops = 4;
static_assert(kHearFrames % kFrames == 0, "hear length is a whole number of blocks");
static constexpr UBaseType_t kAudioPriority = 19;
static constexpr UBaseType_t kNamPriority = 18;

static esp_codec_dev_handle_t s_dev = nullptr;
static nam::DSP *s_dsp = nullptr;
static TaskHandle_t s_nam_task = nullptr;
static float s_output_gain_lin = 1.0f;
static float s_output_gain_db = 0.0f;
static uint32_t s_budget = 0;

static std::atomic<uint32_t> s_gain_bits{0x3f800000u}; /* 1.0f */
static std::atomic<uint32_t> s_gain_db_bits{0};
static std::atomic<uint32_t> s_bypass{0};

static std::atomic<uint32_t> s_blocks{0};
static std::atomic<uint32_t> s_nam_blocks{0};
static std::atomic<uint32_t> s_nam_played{0};
static std::atomic<uint32_t> s_missed{0};
static std::atomic<uint32_t> s_io_errors{0};
static std::atomic<uint32_t> s_cycles_max{0};
static std::atomic<uint32_t> s_cycles_mean{0};
static std::atomic<uint32_t> s_output_nam{0};

static uint64_t s_wall_origin = 0;
static uint32_t s_idle0_origin = 0;
static uint32_t s_idle1_origin = 0;
static std::atomic<uint32_t> s_origin_ready{0};

/* nam_task is the only writer. audio_task reads them after s_done_seq. */
static int16_t s_job_in[kSamples];
static int16_t s_job_out[kSamples];
static uint32_t s_done_cycles = 0;
static uint32_t s_done_ok = 0;
static std::atomic<uint32_t> s_submit_seq{0};
static std::atomic<uint32_t> s_done_seq{0};
static std::atomic<uint32_t> s_hold{0};
static std::atomic<uint32_t> s_inflight{0};
static portMUX_TYPE s_dsp_mux = portMUX_INITIALIZER_UNLOCKED;

/* 0 live, 1 capture, 2 silence, 3 playback. The audio task is the only codec caller. */
static std::atomic<int> s_hear_mode{0};
static TaskHandle_t s_hear_waiter = nullptr;
static int16_t *s_hear_in = nullptr;
static int16_t *s_hear_out = nullptr;
static int s_hear_pos = 0;

static float bits_to_float(uint32_t bits)
{
    float value = 0.0f;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static uint32_t float_to_bits(float value)
{
    uint32_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static int busy_pct(uint32_t idle_now, uint32_t idle_origin, uint64_t wall_now)
{
    if (s_origin_ready.load(std::memory_order_acquire) == 0 || wall_now <= s_wall_origin) {
        return 0;
    }
    const uint64_t wall = wall_now - s_wall_origin;
    const uint32_t idle = idle_now - idle_origin;
    uint64_t idle_pct = (static_cast<uint64_t>(idle) * 100ull) / wall;
    if (idle_pct > 100) {
        idle_pct = 100;
    }
    return static_cast<int>(100 - idle_pct);
}

void audio_task_set_input_gain_db(float db)
{
    s_gain_db_bits.store(float_to_bits(db), std::memory_order_relaxed);
    s_gain_bits.store(float_to_bits(nam_amp_db_to_linear(db)), std::memory_order_relaxed);
}

void audio_task_set_bypass(int bypass)
{
    s_bypass.store(bypass ? 1u : 0u, std::memory_order_relaxed);
}

void audio_task_copy_stats(audio_task_stats *out)
{
    if (out == nullptr) {
        return;
    }
    out->blocks = s_blocks.load(std::memory_order_relaxed);
    out->nam_blocks = s_nam_blocks.load(std::memory_order_relaxed);
    out->nam_played = s_nam_played.load(std::memory_order_relaxed);
    out->missed = s_missed.load(std::memory_order_relaxed);
    out->io_errors = s_io_errors.load(std::memory_order_relaxed);
    out->cycles_max = s_cycles_max.load(std::memory_order_relaxed);
    out->cycles_mean = s_cycles_mean.load(std::memory_order_relaxed);
    out->budget_cycles = s_budget;
    out->input_gain_db = bits_to_float(s_gain_db_bits.load(std::memory_order_relaxed));
    out->output_gain_db = s_output_gain_db;
    out->bypass = static_cast<int>(s_bypass.load(std::memory_order_relaxed));
    out->output_nam = static_cast<int>(s_output_nam.load(std::memory_order_relaxed));

    const uint64_t wall = static_cast<uint64_t>(esp_timer_get_time());
    out->cpu0_busy_pct =
        busy_pct(static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(0)), s_idle0_origin, wall);
    out->cpu1_busy_pct =
        busy_pct(static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(1)), s_idle1_origin, wall);
}

static void note_nam_cycles(uint64_t *cycles_sum, uint32_t cycles)
{
    if (cycles > s_cycles_max.load(std::memory_order_relaxed)) {
        s_cycles_max.store(cycles, std::memory_order_relaxed);
    }
    *cycles_sum += cycles;
    const uint32_t nam_blocks = s_nam_blocks.fetch_add(1, std::memory_order_relaxed) + 1;
    s_cycles_mean.store(static_cast<uint32_t>(*cycles_sum / nam_blocks), std::memory_order_relaxed);
}

static void nam_task(void *arg)
{
    (void)arg;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const uint32_t seq = s_submit_seq.load(std::memory_order_acquire);
        const float gain = bits_to_float(s_gain_bits.load(std::memory_order_relaxed));

        nam::DSP *dsp = nullptr;
        float output_gain = 0.0f;
        bool run = false;
        taskENTER_CRITICAL(&s_dsp_mux);
        dsp = s_dsp;
        output_gain = s_output_gain_lin;
        run = s_hold.load(std::memory_order_acquire) == 0 && dsp != nullptr;
        if (run) {
            s_inflight.store(1, std::memory_order_relaxed);
        }
        taskEXIT_CRITICAL(&s_dsp_mux);
        if (!run) {
            s_done_cycles = 0;
            s_done_ok = 0;
            s_done_seq.store(seq, std::memory_order_release);
            continue;
        }

        uint32_t cycles = 0;
        const int rc = nam_amp_process(*dsp, s_job_in, s_job_out, kFrames, gain, output_gain, false, &cycles);
        if (rc != 0) {
            s_io_errors.fetch_add(1, std::memory_order_relaxed);
            s_done_cycles = 0;
            s_done_ok = 0;
            s_done_seq.store(seq, std::memory_order_release);
            s_inflight.store(0, std::memory_order_release);
            continue;
        }
        s_done_cycles = cycles;
        s_done_ok = 1;
        s_done_seq.store(seq, std::memory_order_release);
        s_inflight.store(0, std::memory_order_release);
        /* Three budgets is 4 ms. A WaveNet block is ~70 ms and must yield so IDLE1 runs.
         * The result is already published, so the delay does not hide a finished block. */
        if (cycles > s_budget * 3) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

static void audio_task(void *arg)
{
    (void)arg;
    int16_t input[kSamples];
    int16_t output[kSamples];
    uint64_t cycles_sum = 0;

    s_idle0_origin = static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(0));
    s_idle1_origin = static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(1));
    s_wall_origin = static_cast<uint64_t>(esp_timer_get_time());
    s_origin_ready.store(1, std::memory_order_release);

    while (true) {
        if (esp_codec_dev_read(s_dev, input, sizeof(input)) != ESP_CODEC_DEV_OK) {
            s_io_errors.fetch_add(1, std::memory_order_relaxed);
            vTaskDelay(1);
            continue;
        }

        const int hear = s_hear_mode.load(std::memory_order_acquire);
        if (hear != 0) {
            if (hear == 1 && s_hear_pos < kHearFrames) {
                memcpy(s_hear_in + (s_hear_pos * BOARD_AUDIO_CHANNELS), input, sizeof(input));
                s_hear_pos += kFrames;
                if (esp_codec_dev_write(s_dev, input, sizeof(input)) != ESP_CODEC_DEV_OK) {
                    s_io_errors.fetch_add(1, std::memory_order_relaxed);
                }
                if (s_hear_pos >= kHearFrames) {
                    s_hear_mode.store(2, std::memory_order_release);
                    xTaskNotifyGive(s_hear_waiter);
                }
            } else if (hear == 3 && s_hear_pos < kHearFrames * kHearLoops) {
                const int frame = s_hear_pos % kHearFrames;
                if (esp_codec_dev_write(s_dev, s_hear_out + (frame * BOARD_AUDIO_CHANNELS), sizeof(input)) !=
                    ESP_CODEC_DEV_OK) {
                    s_io_errors.fetch_add(1, std::memory_order_relaxed);
                }
                s_hear_pos += kFrames;
                if (s_hear_pos >= kHearFrames * kHearLoops) {
                    s_hear_mode.store(0, std::memory_order_release);
                    xTaskNotifyGive(s_hear_waiter);
                }
            } else {
                memset(output, 0, sizeof(output));
                if (esp_codec_dev_write(s_dev, output, sizeof(output)) != ESP_CODEC_DEV_OK) {
                    s_io_errors.fetch_add(1, std::memory_order_relaxed);
                }
            }
            s_blocks.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        const bool bypass = s_bypass.load(std::memory_order_relaxed) != 0;
        const bool held = s_hold.load(std::memory_order_acquire) != 0;
        const bool has_model = !held && s_dsp != nullptr;
        const uint32_t submit = s_submit_seq.load(std::memory_order_relaxed);
        const uint32_t done = s_done_seq.load(std::memory_order_acquire);
        const bool nam_ready =
            has_model && !bypass && done == submit && submit != 0 && s_done_ok != 0 && s_done_cycles <= s_budget;
        if (nam_ready) {
            memcpy(output, s_job_out, sizeof(output));
        } else {
            memcpy(output, input, sizeof(output));
        }

        if (esp_codec_dev_write(s_dev, output, sizeof(output)) != ESP_CODEC_DEV_OK) {
            s_io_errors.fetch_add(1, std::memory_order_relaxed);
        }

        s_blocks.fetch_add(1, std::memory_order_relaxed);
        s_output_nam.store(nam_ready ? 1u : 0u, std::memory_order_relaxed);
        if (bypass || held || !has_model) {
            continue;
        }
        if (nam_ready) {
            s_nam_played.fetch_add(1, std::memory_order_relaxed);
        } else if (submit != 0 || done != submit) {
            s_missed.fetch_add(1, std::memory_order_relaxed);
        }
        if (done == submit && s_done_ok != 0) {
            note_nam_cycles(&cycles_sum, s_done_cycles);
        }
        if (done == submit && s_dsp != nullptr) {
            memcpy(s_job_in, input, sizeof(input));
            s_submit_seq.store(submit + 1, std::memory_order_release);
            xTaskNotifyGive(s_nam_task);
        }
    }
}

void audio_task_start(esp_codec_dev_handle_t dev, nam::DSP *dsp, float output_gain_db)
{
    s_dev = dev;
    s_dsp = dsp;
    s_output_gain_db = output_gain_db;
    s_output_gain_lin = nam_amp_db_to_linear(output_gain_db);
    const uint32_t cpu_hz = esp_clk_cpu_freq();
    s_budget = static_cast<uint32_t>((static_cast<uint64_t>(cpu_hz) * kFrames) / BOARD_AUDIO_SAMPLE_RATE_HZ);
    audio_task_set_input_gain_db(0.0f);
    audio_task_set_bypass(0);

    if (xTaskCreatePinnedToCore(nam_task, "nam_task", 24576, nullptr, kNamPriority, &s_nam_task, 1) != pdPASS) {
        ESP_LOGE(TAG, "nam_task create failed");
    }
    if (xTaskCreatePinnedToCore(audio_task, "audio_task", 12288, nullptr, kAudioPriority, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "audio_task create failed");
    }
}

bool audio_task_hold_nam(void)
{
    if (s_nam_task == nullptr) {
        return true;
    }
    s_hold.store(1, std::memory_order_release);
    const TickType_t start = xTaskGetTickCount();
    while (s_inflight.load(std::memory_order_acquire) != 0) {
        if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(2000)) {
            s_hold.store(0, std::memory_order_release);
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return true;
}

void audio_task_release_nam(nam::DSP *dsp, float output_gain_db)
{
    taskENTER_CRITICAL(&s_dsp_mux);
    s_dsp = dsp;
    s_output_gain_db = output_gain_db;
    s_output_gain_lin = nam_amp_db_to_linear(output_gain_db);
    s_done_ok = 0;
    taskEXIT_CRITICAL(&s_dsp_mux);
    s_hold.store(0, std::memory_order_release);
}

int audio_task_hear(void)
{
    if (s_dev == nullptr || s_dsp == nullptr) {
        printf("no model\n");
        return 1;
    }
    if (!audio_task_hold_nam()) {
        printf("model busy\n");
        return 1;
    }

    const size_t bytes = static_cast<size_t>(kHearFrames) * BOARD_AUDIO_CHANNELS * sizeof(int16_t);
    s_hear_in = static_cast<int16_t *>(heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM));
    s_hear_out = static_cast<int16_t *>(heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM));
    if (s_hear_in == nullptr || s_hear_out == nullptr) {
        heap_caps_free(s_hear_in);
        heap_caps_free(s_hear_out);
        s_hear_in = nullptr;
        s_hear_out = nullptr;
        audio_task_release_nam(s_dsp, s_output_gain_db);
        printf("hear alloc failed\n");
        return 1;
    }

    s_hear_waiter = xTaskGetCurrentTaskHandle();
    ulTaskNotifyTake(pdTRUE, 0);
    s_hear_pos = 0;
    printf("hear recording 0.50 s\n");
    s_hear_mode.store(1, std::memory_order_release);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    const int blocks = kHearFrames / kFrames;
    const float input_gain = bits_to_float(s_gain_bits.load(std::memory_order_relaxed));
    printf("hear rendering %d blocks\n", blocks);
    for (int block = 0; block < blocks; block++) {
        int16_t *in = s_hear_in + (block * kSamples);
        int16_t *out = s_hear_out + (block * kSamples);
        uint32_t cycles = 0;
        if (nam_amp_process(*s_dsp, in, out, kFrames, input_gain, s_output_gain_lin, false, &cycles) != 0) {
            s_hear_mode.store(0, std::memory_order_release);
            heap_caps_free(s_hear_in);
            heap_caps_free(s_hear_out);
            s_hear_in = nullptr;
            s_hear_out = nullptr;
            audio_task_release_nam(s_dsp, s_output_gain_db);
            printf("hear render failed\n");
            return 1;
        }
        if ((block % 32) == 0) {
            printf("hear %d/%d\n", block, blocks);
        }
        /* One tick keeps IDLE0 inside the 5 s watchdog while a block takes ~70 ms. */
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    printf("hear playing\n");
    ulTaskNotifyTake(pdTRUE, 0);
    s_hear_pos = 0;
    s_hear_mode.store(3, std::memory_order_release);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    heap_caps_free(s_hear_in);
    heap_caps_free(s_hear_out);
    s_hear_in = nullptr;
    s_hear_out = nullptr;
    audio_task_release_nam(s_dsp, s_output_gain_db);
    printf("hear done\n");
    return 0;
}
