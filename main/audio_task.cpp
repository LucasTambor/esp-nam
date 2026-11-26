#include "audio_task.h"

#include "board_audio.h"
#include "esp_cpu.h"
#include "esp_log.h"
#include "esp_private/esp_clk.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "nam_a2_full_s3_native.hpp"
#include "nam_amp.h"

#include <atomic>
#include <cmath>
#include <cstring>

static const char *TAG = "audio_task";

static constexpr int kFrames = BOARD_AUDIO_BLOCK_FRAMES;
static constexpr int kSamples = kFrames * BOARD_AUDIO_CHANNELS;
static constexpr size_t kSplit = nam_bfp::A2FullS3Native::kStageSplitLayer;
static constexpr UBaseType_t kAudioPriority = 19;
static constexpr UBaseType_t kStageBPriority = 22;
static constexpr uint32_t kFinishWaitCycles = 800000;

static esp_codec_dev_handle_t s_dev = nullptr;
static nam::DSP *s_dsp = nullptr;
static TaskHandle_t s_stage_b_task = nullptr;
static TaskHandle_t s_audio_task = nullptr;
static float s_output_gain_db = 0.0f;
static uint32_t s_budget = 0;

static std::atomic<nam_bfp::A2FullS3Native *> s_engine{nullptr};
static std::atomic<uint32_t> s_gain_bits{0x3f800000u}; /* 1.0f */
static std::atomic<uint32_t> s_gain_db_bits{0};
static std::atomic<uint32_t> s_output_gain_bits{0x3f800000u};
static std::atomic<uint32_t> s_bypass{0};
static std::atomic<uint32_t> s_gate_enabled{1};
static std::atomic<uint32_t> s_gate_open_bits{0};
static std::atomic<uint32_t> s_gate_close_bits{0};
static std::atomic<uint32_t> s_gate_release_bits{0};
static std::atomic<int> s_gate_hold_samples{1440};
static std::atomic<uint32_t> s_gate_threshold_bits{0};
static std::atomic<uint32_t> s_gate_release_ms_bits{0};
static std::atomic<uint32_t> s_gate_is_open{0};
static float s_gate_envelope = 0.0f;
static float s_gate_gain = 1.0f;
static int s_gate_hold = 0;
static bool s_gate_open = false;

static std::atomic<uint32_t> s_blocks{0};
static std::atomic<uint32_t> s_nam_blocks{0};
static std::atomic<uint32_t> s_nam_played{0};
static std::atomic<uint32_t> s_missed{0};
static std::atomic<uint32_t> s_io_errors{0};
static std::atomic<uint32_t> s_cycles_max{0};
static std::atomic<uint32_t> s_stage_a_mean{0};
static std::atomic<uint32_t> s_stage_b_mean{0};
static std::atomic<uint32_t> s_overflows{0};
static std::atomic<uint32_t> s_output_nam{0};

static uint64_t s_wall_origin = 0;
static uint32_t s_idle0_origin = 0;
static uint32_t s_idle1_origin = 0;
static std::atomic<uint32_t> s_origin_ready{0};

static std::atomic<uint32_t> s_hold{0};
static std::atomic<uint32_t> s_stage_a_busy{0};
static std::atomic<uint32_t> s_stage_b_busy{0};
static std::atomic<uint32_t> s_split_ready{0};
static std::atomic<uint32_t> s_stage_b_done{0};
static std::atomic<uint32_t> s_primed{0};
static std::atomic<uint32_t> s_fallback_job{0};
static uint32_t s_phase = 0;
static uint32_t s_b_index = 0;

alignas(16) static nam_bfp::A2FullS3Native::BlockScratch s_scratch[2];
static float s_stage_in[kFrames];
static float s_stage_out[kFrames];
static int16_t s_tx_ready[kSamples];
static int16_t s_job_in[kSamples];
static int16_t s_job_out[kSamples];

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

static void note_max(uint32_t cycles)
{
    uint32_t prev = s_cycles_max.load(std::memory_order_relaxed);
    while (cycles > prev && !s_cycles_max.compare_exchange_weak(prev, cycles, std::memory_order_relaxed)) {
    }
}

static int16_t clamp_i16(float sample)
{
    if (sample > 1.0f) {
        sample = 1.0f;
    } else if (sample < -1.0f) {
        sample = -1.0f;
    }
    int scaled = 0;
    asm volatile("round.s %0, %1, 0" : "=a"(scaled) : "f"(sample * 32767.0f));
    if (scaled > 32767) {
        scaled = 32767;
    } else if (scaled < -32768) {
        scaled = -32768;
    }
    return static_cast<int16_t>(scaled);
}

/* Envelope gate. Open threshold, 6 dB hysteresis, 30 ms hold, release-pole gain slew.
 * State stays on Core 0. A closed gate keeps the idle floor out of the model. */
static void gate_apply(float *samples, int count)
{
    if (s_gate_enabled.load(std::memory_order_relaxed) == 0) {
        s_gate_is_open.store(1, std::memory_order_relaxed);
        return;
    }
    constexpr float kAttackPole = 0.9f;
    const float open_level = bits_to_float(s_gate_open_bits.load(std::memory_order_relaxed));
    const float close_level = bits_to_float(s_gate_close_bits.load(std::memory_order_relaxed));
    const float release_pole = bits_to_float(s_gate_release_bits.load(std::memory_order_relaxed));
    const int hold_samples = s_gate_hold_samples.load(std::memory_order_relaxed);
    float envelope = s_gate_envelope;
    float gain = s_gate_gain;
    int hold = s_gate_hold;
    bool is_open = s_gate_open;
    for (int i = 0; i < count; i++) {
        const float magnitude = fabsf(samples[i]);
        envelope = magnitude > envelope ? magnitude + kAttackPole * (envelope - magnitude)
                                        : magnitude + release_pole * (envelope - magnitude);
        if (is_open) {
            if (envelope < close_level) {
                if (hold > 0) {
                    --hold;
                } else {
                    is_open = false;
                }
            } else {
                hold = hold_samples;
            }
        } else if (envelope > open_level) {
            is_open = true;
            hold = hold_samples;
        }
        const float target = is_open ? 1.0f : 0.0f;
        gain = target + release_pole * (gain - target);
        samples[i] *= gain;
    }
    s_gate_envelope = envelope;
    s_gate_gain = gain;
    s_gate_hold = hold;
    s_gate_open = is_open;
    s_gate_is_open.store(is_open ? 1u : 0u, std::memory_order_relaxed);
}

static void pack_mono(const float *samples, int16_t *pcm)
{
    for (int i = 0; i < kFrames; i++) {
        const int16_t sample = clamp_i16(samples[i]);
        pcm[i * 2] = sample;
        pcm[i * 2 + 1] = sample;
    }
}

static bool wait_flag(const std::atomic<uint32_t> &flag, uint32_t budget_cycles)
{
    const uint32_t start = esp_cpu_get_cycle_count();
    while (flag.load(std::memory_order_acquire) == 0) {
        if ((esp_cpu_get_cycle_count() - start) > budget_cycles) {
            return false;
        }
    }
    return true;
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

void audio_task_set_gate(int enabled, float threshold_db, float release_ms)
{
    const float open_level = powf(10.0f, threshold_db * (1.0f / 20.0f));
    const float close_level = powf(10.0f, (threshold_db - 6.0f) * (1.0f / 20.0f));
    const float samples = fmaxf(release_ms, 0.01f) * 0.001f * static_cast<float>(BOARD_AUDIO_SAMPLE_RATE_HZ);
    const float release_pole = expf(-1.0f / samples);
    s_gate_open_bits.store(float_to_bits(open_level), std::memory_order_relaxed);
    s_gate_close_bits.store(float_to_bits(close_level), std::memory_order_relaxed);
    s_gate_release_bits.store(float_to_bits(release_pole), std::memory_order_relaxed);
    s_gate_hold_samples.store(static_cast<int>(0.030f * static_cast<float>(BOARD_AUDIO_SAMPLE_RATE_HZ)),
                              std::memory_order_relaxed);
    s_gate_threshold_bits.store(float_to_bits(threshold_db), std::memory_order_relaxed);
    s_gate_release_ms_bits.store(float_to_bits(release_ms), std::memory_order_relaxed);
    s_gate_enabled.store(enabled ? 1u : 0u, std::memory_order_relaxed);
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
    out->stage_a_cycles = s_stage_a_mean.load(std::memory_order_relaxed);
    out->stage_b_cycles = s_stage_b_mean.load(std::memory_order_relaxed);
    out->cycles_mean = out->stage_a_cycles > out->stage_b_cycles ? out->stage_a_cycles : out->stage_b_cycles;
    out->budget_cycles = s_budget;
    out->overflows = s_overflows.load(std::memory_order_relaxed);
    out->input_gain_db = bits_to_float(s_gain_db_bits.load(std::memory_order_relaxed));
    out->output_gain_db = s_output_gain_db;
    out->gate_threshold_db = bits_to_float(s_gate_threshold_bits.load(std::memory_order_relaxed));
    out->gate_release_ms = bits_to_float(s_gate_release_ms_bits.load(std::memory_order_relaxed));
    out->gate_enabled = static_cast<int>(s_gate_enabled.load(std::memory_order_relaxed));
    out->gate_open = static_cast<int>(s_gate_is_open.load(std::memory_order_relaxed));
    out->bypass = static_cast<int>(s_bypass.load(std::memory_order_relaxed));
    out->output_nam = static_cast<int>(s_output_nam.load(std::memory_order_relaxed));

    const uint64_t wall = static_cast<uint64_t>(esp_timer_get_time());
    out->cpu0_busy_pct =
        busy_pct(static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(0)), s_idle0_origin, wall);
    out->cpu1_busy_pct =
        busy_pct(static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(1)), s_idle1_origin, wall);
}

static void stage_b_task(void *arg)
{
    (void)arg;
    uint64_t cycles_sum = 0;
    uint32_t cycles_count = 0;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (s_fallback_job.load(std::memory_order_acquire) != 0) {
            nam::DSP *dsp = s_dsp;
            uint32_t cycles = 0;
            if (dsp != nullptr) {
                const int rc = nam_amp_process(*dsp, s_job_in, s_job_out, kFrames,
                                               bits_to_float(s_gain_bits.load(std::memory_order_relaxed)),
                                               bits_to_float(s_output_gain_bits.load(std::memory_order_relaxed)), &cycles);
                if (rc != 0) {
                    s_io_errors.fetch_add(1, std::memory_order_relaxed);
                    cycles = 0;
                }
            }
            note_max(cycles);
            cycles_sum += cycles;
            cycles_count++;
            s_stage_b_mean.store(static_cast<uint32_t>(cycles_sum / cycles_count), std::memory_order_relaxed);
            s_nam_blocks.fetch_add(1, std::memory_order_relaxed);
            s_fallback_job.store(0, std::memory_order_release);
            s_stage_b_done.store(1, std::memory_order_release);
            s_stage_b_busy.store(0, std::memory_order_release);
            if (s_audio_task != nullptr) {
                xTaskNotifyGive(s_audio_task);
            }
            continue;
        }

        nam_bfp::A2FullS3Native *engine = s_engine.load(std::memory_order_acquire);
        const uint32_t index = s_b_index;
        if (engine == nullptr) {
            s_split_ready.store(1, std::memory_order_release);
            s_stage_b_done.store(1, std::memory_order_release);
            s_stage_b_busy.store(0, std::memory_order_release);
            continue;
        }

        const uint32_t start = esp_cpu_get_cycle_count();
        engine->process_layers(s_scratch[index], kSplit, kSplit + 1);
        s_split_ready.store(1, std::memory_order_release);
        engine->process_layers(s_scratch[index], kSplit + 1, nam_bfp::A2FullS3Native::kLayerCount);
        engine->finish_block(s_scratch[index], s_stage_out,
                             bits_to_float(s_output_gain_bits.load(std::memory_order_relaxed)));
        pack_mono(s_stage_out, s_tx_ready);
        const uint32_t cycles = esp_cpu_get_cycle_count() - start;
        note_max(cycles);
        cycles_sum += cycles;
        cycles_count++;
        s_stage_b_mean.store(static_cast<uint32_t>(cycles_sum / cycles_count), std::memory_order_relaxed);
        s_overflows.store(engine->overflow_count(), std::memory_order_relaxed);
        s_nam_blocks.fetch_add(1, std::memory_order_relaxed);
        s_stage_b_done.store(1, std::memory_order_release);
        s_stage_b_busy.store(0, std::memory_order_release);
        if (s_audio_task != nullptr) {
            xTaskNotifyGive(s_audio_task);
        }
    }
}

static void audio_task(void *arg)
{
    (void)arg;
    int16_t input[kSamples];
    int16_t output[kSamples];
    uint64_t cycles_sum = 0;
    uint32_t cycles_count = 0;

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
        nam_bfp::A2FullS3Native *engine = s_engine.load(std::memory_order_acquire);
        const bool run_native = engine != nullptr && !bypass && !held;
        const bool run_fallback = !run_native && s_dsp != nullptr && !bypass && !held;
        bool nam_ready = false;

        if (run_native) {
            s_stage_a_busy.store(1, std::memory_order_release);
            const bool primed = s_primed.load(std::memory_order_acquire) != 0;
            if (primed) {
                s_b_index = s_phase ^ 1u;
                s_split_ready.store(0, std::memory_order_relaxed);
                s_stage_b_done.store(0, std::memory_order_relaxed);
                s_stage_b_busy.store(1, std::memory_order_release);
                xTaskNotifyGive(s_stage_b_task);
            }

            const uint32_t start = esp_cpu_get_cycle_count();
            const bool gated = s_gate_enabled.load(std::memory_order_relaxed) != 0;
            for (int i = 0; i < kFrames; i++) {
                s_stage_in[i] = static_cast<float>(input[i * 2]) * (1.0f / 32768.0f);
            }
            if (gated) {
                gate_apply(s_stage_in, kFrames);
            } else {
                s_gate_is_open.store(1, std::memory_order_relaxed);
            }
            engine->begin_block(s_stage_in, kFrames, s_scratch[s_phase],
                                bits_to_float(s_gain_bits.load(std::memory_order_relaxed)));
            engine->process_layers(s_scratch[s_phase], 0, kSplit - 1);
            if (primed) {
                while (s_split_ready.load(std::memory_order_acquire) == 0) {
                }
            }
            engine->process_layers(s_scratch[s_phase], kSplit - 1, kSplit);
            const uint32_t stage_a_cycles = esp_cpu_get_cycle_count() - start;
            note_max(stage_a_cycles);
            cycles_sum += stage_a_cycles;
            cycles_count++;
            s_stage_a_mean.store(static_cast<uint32_t>(cycles_sum / cycles_count), std::memory_order_relaxed);

            if (primed) {
                const bool finished = wait_flag(s_stage_b_done, kFinishWaitCycles);
                if (finished) {
                    memcpy(output, s_tx_ready, sizeof(output));
                    nam_ready = true;
                    s_nam_played.fetch_add(1, std::memory_order_relaxed);
                } else if (gated) {
                    pack_mono(s_stage_in, output);
                    s_missed.fetch_add(1, std::memory_order_relaxed);
                } else {
                    memcpy(output, input, sizeof(output));
                    s_missed.fetch_add(1, std::memory_order_relaxed);
                }
            } else if (gated) {
                pack_mono(s_stage_in, output);
            } else {
                memcpy(output, input, sizeof(output));
            }

            if (esp_codec_dev_write(s_dev, output, sizeof(output)) != ESP_CODEC_DEV_OK) {
                s_io_errors.fetch_add(1, std::memory_order_relaxed);
            }
            if (primed && !nam_ready) {
                while (s_stage_b_done.load(std::memory_order_acquire) == 0) {
                }
            }
            s_phase ^= 1u;
            s_primed.store(1, std::memory_order_release);
            s_stage_a_busy.store(0, std::memory_order_release);
        } else if (run_fallback) {
            s_stage_a_busy.store(1, std::memory_order_release);
            const bool gated = s_gate_enabled.load(std::memory_order_relaxed) != 0;
            if (gated) {
                for (int i = 0; i < kFrames; i++) {
                    s_stage_in[i] = static_cast<float>(input[i * 2]) * (1.0f / 32768.0f);
                }
                gate_apply(s_stage_in, kFrames);
                pack_mono(s_stage_in, s_job_in);
            } else {
                s_gate_is_open.store(1, std::memory_order_relaxed);
                memcpy(s_job_in, input, sizeof(input));
            }
            s_stage_b_done.store(0, std::memory_order_relaxed);
            s_fallback_job.store(1, std::memory_order_release);
            s_stage_b_busy.store(1, std::memory_order_release);
            xTaskNotifyGive(s_stage_b_task);
            const bool finished = wait_flag(s_stage_b_done, s_budget * 3u);
            if (finished) {
                memcpy(output, s_job_out, sizeof(output));
                nam_ready = true;
                s_nam_played.fetch_add(1, std::memory_order_relaxed);
            } else if (gated) {
                pack_mono(s_stage_in, output);
                s_missed.fetch_add(1, std::memory_order_relaxed);
            } else {
                memcpy(output, input, sizeof(output));
                s_missed.fetch_add(1, std::memory_order_relaxed);
            }
            if (esp_codec_dev_write(s_dev, output, sizeof(output)) != ESP_CODEC_DEV_OK) {
                s_io_errors.fetch_add(1, std::memory_order_relaxed);
            }
            if (!nam_ready) {
                while (s_stage_b_done.load(std::memory_order_acquire) == 0) {
                }
            }
            s_primed.store(0, std::memory_order_release);
            s_stage_a_busy.store(0, std::memory_order_release);
        } else {
            s_gate_is_open.store(1, std::memory_order_relaxed);
            s_primed.store(0, std::memory_order_release);
            memcpy(output, input, sizeof(output));
            if (esp_codec_dev_write(s_dev, output, sizeof(output)) != ESP_CODEC_DEV_OK) {
                s_io_errors.fetch_add(1, std::memory_order_relaxed);
            }
        }

        s_blocks.fetch_add(1, std::memory_order_relaxed);
        s_output_nam.store(nam_ready ? 1u : 0u, std::memory_order_relaxed);
    }
}

static void silence_idle_watchdog(void)
{
    const esp_task_wdt_config_t wdt = {
        .timeout_ms = 5000,
        .idle_core_mask = 0,
        .trigger_panic = false,
    };
    esp_task_wdt_deinit();
    const esp_err_t err = esp_task_wdt_init(&wdt);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "task watchdog idle mask not cleared: %s", esp_err_to_name(err));
    }
}

void audio_task_start(esp_codec_dev_handle_t dev, nam::DSP *dsp, float output_gain_db)
{
    s_dev = dev;
    s_dsp = dsp;
    s_engine.store(nullptr, std::memory_order_relaxed);
    s_output_gain_db = output_gain_db;
    s_output_gain_bits.store(float_to_bits(nam_amp_db_to_linear(output_gain_db)), std::memory_order_relaxed);
    const uint32_t cpu_hz = esp_clk_cpu_freq();
    s_budget = static_cast<uint32_t>((static_cast<uint64_t>(cpu_hz) * kFrames) / BOARD_AUDIO_SAMPLE_RATE_HZ);
    audio_task_set_input_gain_db(0.0f);
    audio_task_set_bypass(0);
    audio_task_set_gate(1, -60.0f, 120.0f);
    silence_idle_watchdog();

    const uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    if (xTaskCreatePinnedToCoreWithCaps(stage_b_task, "nam_stage_b", 8192, nullptr, kStageBPriority, &s_stage_b_task, 1,
                                        caps) != pdPASS) {
        ESP_LOGE(TAG, "nam_stage_b create failed");
    }
    if (xTaskCreatePinnedToCoreWithCaps(audio_task, "audio_task", 8192, nullptr, kAudioPriority, &s_audio_task, 0,
                                        caps) != pdPASS) {
        ESP_LOGE(TAG, "audio_task create failed");
    }
    ESP_LOGI(TAG, "audio Core0 prio %u, stage B Core1 prio %u, split layer %u", static_cast<unsigned>(kAudioPriority),
             static_cast<unsigned>(kStageBPriority), static_cast<unsigned>(kSplit));
}

bool audio_task_hold_nam(void)
{
    if (s_audio_task == nullptr) {
        return true;
    }
    s_hold.store(1, std::memory_order_release);
    const TickType_t start = xTaskGetTickCount();
    while (s_stage_a_busy.load(std::memory_order_acquire) != 0 || s_stage_b_busy.load(std::memory_order_acquire) != 0) {
        if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(2000)) {
            s_hold.store(0, std::memory_order_release);
            return false;
        }
        vTaskDelay(1);
    }
    s_primed.store(0, std::memory_order_release);
    return true;
}

void audio_task_release_nam(nam::DSP *dsp, float output_gain_db)
{
    s_engine.store(nullptr, std::memory_order_release);
    s_dsp = dsp;
    s_output_gain_db = output_gain_db;
    s_output_gain_bits.store(float_to_bits(nam_amp_db_to_linear(output_gain_db)), std::memory_order_relaxed);
    s_primed.store(0, std::memory_order_release);
    s_hold.store(0, std::memory_order_release);
}

void audio_task_release_native(nam_bfp::A2FullS3Native *engine, float output_gain_db)
{
    s_dsp = nullptr;
    s_output_gain_db = output_gain_db;
    s_output_gain_bits.store(float_to_bits(nam_amp_db_to_linear(output_gain_db)), std::memory_order_relaxed);
    s_primed.store(0, std::memory_order_release);
    s_engine.store(engine, std::memory_order_release);
    s_hold.store(0, std::memory_order_release);
}
