#include "audio_task.h"

#include "a2_esp_s3.h"
#include "board_audio.h"
#include "esp_cpu.h"
#include "esp_log.h"
#include "esp_private/esp_clk.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "nam_amp.h"
#include "namb.h"

#include <atomic>
#include <cstring>

static const char *TAG = "audio_task";

static constexpr int kFrames = BOARD_AUDIO_BLOCK_FRAMES;
static constexpr int kSamples = kFrames * BOARD_AUDIO_CHANNELS;
static constexpr UBaseType_t kAudioPriority = 19;
static constexpr UBaseType_t kNamPriority = 19;
static constexpr UBaseType_t kWorkerPriority = 18;
static constexpr uint64_t kDeadlineUs = 1100;

static esp_codec_dev_handle_t s_dev = nullptr;
static nam::DSP *s_dsp = nullptr;
static TaskHandle_t s_nam_task = nullptr;
static TaskHandle_t s_audio_task = nullptr;
static TaskHandle_t s_worker_task = nullptr;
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

static int16_t s_job_in[kSamples];
static int16_t s_job_out[kSamples];
static uint32_t s_done_cycles = 0;
static uint32_t s_done_ok = 0;
static std::atomic<uint32_t> s_submit_seq{0};
static std::atomic<uint32_t> s_done_seq{0};
static std::atomic<uint32_t> s_hold{0};
static std::atomic<uint32_t> s_inflight{0};
static portMUX_TYPE s_dsp_mux = portMUX_INITIALIZER_UNLOCKED;

/* Cache-line padded parallel sync between Core 1 nam_task and Core 0 worker. */
alignas(64) static std::atomic<uint32_t> s_worker_go{0};
alignas(64) static std::atomic<uint32_t> s_worker_done{0};
alignas(64) static std::atomic<uint32_t> s_block_active{0};
alignas(64) static int s_worker_begin = 0;
alignas(64) static int s_worker_end = 0;
alignas(64) static void *s_worker_ctx = nullptr;

static esp_timer_handle_t s_deadline_timer = nullptr;
static std::atomic<uint32_t> s_deadline_fired{0};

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

static void note_nam_cycles(uint32_t cycles)
{
    static uint64_t cycles_sum = 0;
    if (cycles > s_cycles_max.load(std::memory_order_relaxed)) {
        s_cycles_max.store(cycles, std::memory_order_relaxed);
    }
    cycles_sum += cycles;
    const uint32_t nam_blocks = s_nam_blocks.fetch_add(1, std::memory_order_relaxed) + 1;
    s_cycles_mean.store(static_cast<uint32_t>(cycles_sum / nam_blocks), std::memory_order_relaxed);
}

static void run_frame_range(void *ctx, int begin, int end)
{
    auto *job = static_cast<nam::wavenet::a2_esp_s3::FrameJob *>(ctx);
    if (job == nullptr || job->model == nullptr) {
        return;
    }
    if (job->layer >= 0) {
        job->model->run_layer_frames(job->layer, job->cond, begin, end);
    } else if (job->head_out != nullptr) {
        job->model->run_head_frames(job->head_out, begin, end);
    }
}

static void parallel_dispatch(int begin, int end, void *ctx)
{
    /* Reset/prewarm runs on the console task. The worker is asleep unless
     * audio_task has published a live block. Run that slice inline. */
    if (s_block_active.load(std::memory_order_acquire) == 0) {
        run_frame_range(ctx, begin, end);
        return;
    }
    s_worker_begin = begin;
    s_worker_end = end;
    s_worker_ctx = ctx;
    s_worker_done.store(0, std::memory_order_relaxed);
    s_worker_go.store(1, std::memory_order_release);
    /* Yield, do not xTaskNotifyGive. A Core 1 notify of a Core 0 task waits
     * for the other scheduler and deadlocks while audio_task is still running. */
    while (s_worker_done.load(std::memory_order_acquire) == 0) {
        taskYIELD();
    }
}

static void nam_worker0(void *arg)
{
    (void)arg;
    while (true) {
        /* Same-core notify from audio_task. Asleep here so IDLE0 can feed the watchdog. */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        while (s_block_active.load(std::memory_order_acquire) != 0) {
            if (s_worker_go.load(std::memory_order_acquire) == 0) {
                taskYIELD();
                continue;
            }
            const int begin = s_worker_begin;
            const int end = s_worker_end;
            void *ctx = s_worker_ctx;
            run_frame_range(ctx, begin, end);
            s_worker_go.store(0, std::memory_order_relaxed);
            s_worker_done.store(1, std::memory_order_release);
        }
    }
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
            s_block_active.store(0, std::memory_order_release);
            if (s_audio_task != nullptr) {
                xTaskNotifyGive(s_audio_task);
            }
            continue;
        }

        uint32_t cycles = 0;
        const int rc = nam_amp_process(*dsp, s_job_in, s_job_out, kFrames, gain, output_gain, &cycles);
        if (rc != 0) {
            s_io_errors.fetch_add(1, std::memory_order_relaxed);
            s_done_cycles = 0;
            s_done_ok = 0;
        } else {
            s_done_cycles = cycles;
            s_done_ok = 1;
            note_nam_cycles(cycles);
        }
        s_done_seq.store(seq, std::memory_order_release);
        s_inflight.store(0, std::memory_order_release);
        s_block_active.store(0, std::memory_order_release);
        if (s_audio_task != nullptr) {
            xTaskNotifyGive(s_audio_task);
        }
    }
}

static void IRAM_ATTR deadline_timer_cb(void *arg)
{
    (void)arg;
    s_deadline_fired.store(1, std::memory_order_release);
    if (s_audio_task != nullptr) {
        BaseType_t hp = pdFALSE;
        vTaskNotifyGiveFromISR(s_audio_task, &hp);
        if (hp) {
            portYIELD_FROM_ISR();
        }
    }
}

static void audio_task(void *arg)
{
    (void)arg;
    int16_t input[kSamples];
    int16_t output[kSamples];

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

        const bool bypass = s_bypass.load(std::memory_order_relaxed) != 0;
        const bool held = s_hold.load(std::memory_order_acquire) != 0;
        const bool has_model = !held && s_dsp != nullptr;

        bool nam_ready = false;
        if (has_model && !bypass && s_inflight.load(std::memory_order_acquire) != 0) {
            memcpy(output, input, sizeof(output));
            s_missed.fetch_add(1, std::memory_order_relaxed);
        } else if (has_model && !bypass) {
            memcpy(s_job_in, input, sizeof(input));
            const uint32_t seq = s_submit_seq.load(std::memory_order_relaxed) + 1;
            s_submit_seq.store(seq, std::memory_order_release);
            s_deadline_fired.store(0, std::memory_order_relaxed);
            (void)esp_timer_start_once(s_deadline_timer, kDeadlineUs);
            /* Wake the worker on this core before nam_task can enter parallel_dispatch.
             * A Core 1 notify of a Core 0 task deadlocks in the scheduler. */
            s_block_active.store(1, std::memory_order_release);
            if (s_worker_task != nullptr) {
                xTaskNotifyGive(s_worker_task);
            }
            while (ulTaskNotifyTake(pdTRUE, 0) != 0) {
            }
            xTaskNotifyGive(s_nam_task);

            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            (void)esp_timer_stop(s_deadline_timer);

            const uint32_t done = s_done_seq.load(std::memory_order_acquire);
            const bool timed_out = s_deadline_fired.load(std::memory_order_acquire) != 0;
            nam_ready = !timed_out && done == seq && s_done_ok != 0 && s_done_cycles <= s_budget;
            if (nam_ready) {
                memcpy(output, s_job_out, sizeof(output));
                s_nam_played.fetch_add(1, std::memory_order_relaxed);
            } else {
                memcpy(output, input, sizeof(output));
                s_missed.fetch_add(1, std::memory_order_relaxed);
            }
        } else {
            memcpy(output, input, sizeof(output));
        }

        if (esp_codec_dev_write(s_dev, output, sizeof(output)) != ESP_CODEC_DEV_OK) {
            s_io_errors.fetch_add(1, std::memory_order_relaxed);
        }

        s_blocks.fetch_add(1, std::memory_order_relaxed);
        s_output_nam.store(nam_ready ? 1u : 0u, std::memory_order_relaxed);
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

    const esp_timer_create_args_t timer_args = {
        .callback = &deadline_timer_cb,
        .arg = nullptr,
        .dispatch_method = ESP_TIMER_ISR,
        .name = "nam_dl",
        .skip_unhandled_events = true,
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_deadline_timer));

    nam::namb_set_parallel_fn(parallel_dispatch);

    if (xTaskCreatePinnedToCore(nam_worker0, "nam_worker0", 16384, nullptr, kWorkerPriority, &s_worker_task, 0) !=
        pdPASS) {
        ESP_LOGE(TAG, "nam_worker0 create failed");
    }
    if (xTaskCreatePinnedToCore(nam_task, "nam_task", 24576, nullptr, kNamPriority, &s_nam_task, 1) != pdPASS) {
        ESP_LOGE(TAG, "nam_task create failed");
    }
    if (xTaskCreatePinnedToCore(audio_task, "audio_task", 12288, nullptr, kAudioPriority, &s_audio_task, 0) !=
        pdPASS) {
        ESP_LOGE(TAG, "audio_task create failed");
    }
    ESP_LOGI(TAG, "audio Core0 prio %u, nam Core1 prio %u, worker0 Core0 prio %u, deadline %llu us",
             static_cast<unsigned>(kAudioPriority), static_cast<unsigned>(kNamPriority),
             static_cast<unsigned>(kWorkerPriority), static_cast<unsigned long long>(kDeadlineUs));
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
