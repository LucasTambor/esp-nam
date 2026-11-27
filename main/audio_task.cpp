#include "audio_task.h"

#include "a2_lite_p4.h"
#include "board_audio.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_log.h"
#include "esp_private/esp_clk.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nam_amp.h"
#include "namb.h"
#include "sdkconfig.h"
#include "usb_audio.h"

#ifdef CONFIG_ESP_NAM_P4_PIE
#include "nam_p4.h"
#endif

#ifdef CONFIG_ESP_NAM_TONE_EQ
#include "tone_eq.h"
#endif

#include <atomic>
#include <cmath>
#include <cstring>

static const char *TAG = "audio_task";

static constexpr int kFrames = BOARD_AUDIO_BLOCK_FRAMES;
static constexpr int kSamples = kFrames * BOARD_AUDIO_CHANNELS;
static constexpr UBaseType_t kAudioPriority = 19;
#if !CONFIG_FREERTOS_UNICORE
static constexpr UBaseType_t kStageBPriority = 22;
#endif

#ifdef CONFIG_ESP_NAM_CODEC
static constexpr uint32_t kDefaultRoute = AUDIO_ROUTE_I2S;
#else
static constexpr uint32_t kDefaultRoute = AUDIO_ROUTE_USB;
#endif

static esp_codec_dev_handle_t s_dev = nullptr;
static nam::DSP *s_dsp = nullptr;
#if !CONFIG_FREERTOS_UNICORE
static TaskHandle_t s_stage_b_task = nullptr;
#endif
static TaskHandle_t s_audio_task = nullptr;
static esp_timer_handle_t s_pacer_timer = nullptr;
static uint32_t s_budget = 0;
static uint32_t s_wait_budget = 0;

static std::atomic<uint32_t> s_in_route_pref{kDefaultRoute};
static std::atomic<uint32_t> s_out_route_pref{kDefaultRoute};
static std::atomic<int> s_usb_in_ch{1};
static std::atomic<int> s_usb_out_vol{85};

static std::atomic<uint32_t> s_gain_bits{0x3f800000u}; /* 1.0f */
static std::atomic<uint32_t> s_gain_db_bits{0};
static std::atomic<uint32_t> s_model_norm_db_bits{0};
static std::atomic<uint32_t> s_model_norm_lin_bits{0x3f800000u};
static std::atomic<uint32_t> s_output_trim_db_bits{0};
static std::atomic<uint32_t> s_output_trim_lin_bits{0x3f800000u};
static std::atomic<uint32_t> s_output_gain_bits{0x3f800000u};
static std::atomic<uint32_t> s_bypass{0};

#ifdef CONFIG_ESP_NAM_NOISE_GATE
static std::atomic<uint32_t> s_gate_enabled{1};
static std::atomic<uint32_t> s_gate_is_open{0};
#else
static std::atomic<uint32_t> s_gate_enabled{0};
static std::atomic<uint32_t> s_gate_is_open{1};
#endif

#ifdef CONFIG_ESP_NAM_TONE_EQ
static tone_eq_t *s_tone_eq = nullptr;
static std::atomic<uint32_t> s_eq_enabled{1};
static std::atomic<uint32_t> s_eq_gen{1};
static uint32_t s_applied_eq_gen = 0;
static bool s_prev_eq_active = false;
#else
static std::atomic<uint32_t> s_eq_enabled{0};
#endif
static std::atomic<uint32_t> s_eq_bass_bits{0x40a00000u};   /* 5.0f */
static std::atomic<uint32_t> s_eq_mid_bits{0x40a00000u};    /* 5.0f */
static std::atomic<uint32_t> s_eq_treble_bits{0x40a00000u}; /* 5.0f */

#ifdef CONFIG_ESP_NAM_CAB_IR
static cab_ir_t *s_cab_ir = nullptr;
static std::atomic<uint32_t> s_ir_enabled{1};
static bool s_prev_ir_active = false;
#else
static std::atomic<uint32_t> s_ir_enabled{0};
#endif
static SemaphoreHandle_t s_swap_mutex = nullptr;

static std::atomic<uint32_t> s_gate_open_bits{0};
static std::atomic<uint32_t> s_gate_close_bits{0};
static std::atomic<uint32_t> s_gate_release_bits{0};
static std::atomic<int> s_gate_hold_samples{1440};
static std::atomic<uint32_t> s_gate_threshold_bits{0};
static std::atomic<uint32_t> s_gate_release_ms_bits{0};
#ifdef CONFIG_ESP_NAM_NOISE_GATE
static float s_gate_envelope = 0.0f;
static float s_gate_gain = 1.0f;
static int s_gate_hold = 0;
static bool s_gate_open = false;
#endif

static std::atomic<uint32_t> s_blocks{0};
static std::atomic<uint32_t> s_nam_blocks{0};
static std::atomic<uint32_t> s_nam_played{0};
static std::atomic<uint32_t> s_missed{0};
static std::atomic<uint32_t> s_io_errors{0};
static std::atomic<uint32_t> s_cycles_max{0};
static std::atomic<uint32_t> s_stage_a_mean{0};
static std::atomic<uint32_t> s_stage_b_mean{0};
static std::atomic<uint32_t> s_ir_cycles_mean{0};
static std::atomic<uint32_t> s_reset_cycles{0};
static std::atomic<uint32_t> s_output_nam{0};
static std::atomic<uint32_t> s_output_ir{0};
static std::atomic<uint32_t> s_in_peak_bits{0};
static std::atomic<uint32_t> s_out_peak_bits{0};
static float s_in_peak_env = 0.0f;
static float s_out_peak_env = 0.0f;

static uint64_t s_wall_origin = 0;
static uint32_t s_idle0_origin = 0;
#if !CONFIG_FREERTOS_UNICORE
static uint32_t s_idle1_origin = 0;
#endif
static std::atomic<uint32_t> s_origin_ready{0};

static std::atomic<uint32_t> s_hold{0};
static std::atomic<uint32_t> s_stage_a_busy{0};
static std::atomic<uint32_t> s_stage_b_busy{0};
#if !CONFIG_FREERTOS_UNICORE
static std::atomic<uint32_t> s_stage_b_done{0};
static std::atomic<uint32_t> s_fallback_job{0};
#endif

static uint64_t s_cycles_sum = 0;
static uint32_t s_cycles_count = 0;
#ifdef CONFIG_ESP_NAM_CAB_IR
static uint64_t s_ir_cycles_sum = 0;
static uint32_t s_ir_cycles_count = 0;
#endif

static float s_stage_in[kFrames];
alignas(16) static float s_job_in_f32[kFrames];
alignas(16) static float s_job_out_f32[kFrames];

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

static uint32_t sanitize_route_pref(int route)
{
#if defined(CONFIG_ESP_NAM_CODEC) && defined(CONFIG_ESP_NAM_USB_AUDIO)
    return route == AUDIO_ROUTE_USB ? AUDIO_ROUTE_USB : AUDIO_ROUTE_I2S;
#elif defined(CONFIG_ESP_NAM_USB_AUDIO)
    (void)route;
    return AUDIO_ROUTE_USB;
#else
    (void)route;
    return AUDIO_ROUTE_I2S;
#endif
}

static void resolve_effective_routes(bool i2s_hw, int in_pref, int out_pref, int *eff_in, int *eff_out)
{
#if defined(CONFIG_ESP_NAM_CODEC) && defined(CONFIG_ESP_NAM_USB_AUDIO)
    *eff_in = i2s_hw ? in_pref : AUDIO_ROUTE_USB;
    *eff_out = i2s_hw ? out_pref : AUDIO_ROUTE_USB;
#elif defined(CONFIG_ESP_NAM_USB_AUDIO)
    (void)i2s_hw;
    (void)in_pref;
    (void)out_pref;
    *eff_in = AUDIO_ROUTE_USB;
    *eff_out = AUDIO_ROUTE_USB;
#else
    (void)i2s_hw;
    (void)in_pref;
    (void)out_pref;
    *eff_in = AUDIO_ROUTE_I2S;
    *eff_out = AUDIO_ROUTE_I2S;
#endif
}

static void refresh_output_gain_linear(void)
{
    const float norm_db = bits_to_float(s_model_norm_db_bits.load(std::memory_order_relaxed));
    const float trim_db = bits_to_float(s_output_trim_db_bits.load(std::memory_order_relaxed));
    s_model_norm_lin_bits.store(float_to_bits(nam_amp_db_to_linear(norm_db)), std::memory_order_relaxed);
    s_output_trim_lin_bits.store(float_to_bits(nam_amp_db_to_linear(trim_db)), std::memory_order_relaxed);
    s_output_gain_bits.store(float_to_bits(nam_amp_db_to_linear(norm_db + trim_db)), std::memory_order_relaxed);
}

static float linear_to_dbfs(float peak)
{
    if (peak <= 1.0e-5f) {
        return -100.0f;
    }
    const float db = 20.0f * log10f(peak);
    return db < -100.0f ? -100.0f : (db > 0.0f ? 0.0f : db);
}

static float block_mono_peak_f32(const float *mono, bool clamp_unit)
{
    float max_abs = 0.0f;
    for (int i = 0; i < kFrames; i++) {
        const float a = fabsf(mono[i]);
        if (a > max_abs) {
            max_abs = a;
        }
    }
    if (clamp_unit && max_abs > 1.0f) {
        max_abs = 1.0f;
    }
    return max_abs;
}

IRAM_ATTR static void pacer_timer_isr(void *arg)
{
    (void)arg;
    BaseType_t hp_woken = pdFALSE;
    if (s_audio_task != nullptr) {
        vTaskNotifyGiveFromISR(s_audio_task, &hp_woken);
    }
    if (hp_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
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
#if defined(__riscv) && defined(__riscv_flen)
    asm volatile("fcvt.w.s %0, %1, rne" : "=r"(scaled) : "f"(sample * 32767.0f));
#else
    scaled = static_cast<int>(lrintf(sample * 32767.0f));
#endif
    if (scaled > 32767) {
        scaled = 32767;
    } else if (scaled < -32768) {
        scaled = -32768;
    }
    return static_cast<int16_t>(scaled);
}

#ifdef CONFIG_ESP_NAM_NOISE_GATE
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
#endif /* CONFIG_ESP_NAM_NOISE_GATE */

static void pack_mono(const float *samples, int16_t *pcm)
{
    for (int i = 0; i < kFrames; i++) {
        const int16_t sample = clamp_i16(samples[i]);
        pcm[i * 2] = sample;
        pcm[i * 2 + 1] = sample;
    }
}

/* Duplicate left input (LIN1) onto both L and R output slots so ES8388 DAC_INVR (ROUT1 180 deg)
 * maintains I_L + I_R == 0 across the TRRS U6 sleeve switch even in dry bypass. */
static void copy_left_to_dual_mono(const int16_t *in_pcm, int16_t *out_pcm)
{
    for (int i = 0; i < kFrames; i++) {
        const int16_t s = in_pcm[i * 2];
        out_pcm[i * 2] = s;
        out_pcm[i * 2 + 1] = s;
    }
}

#if !CONFIG_FREERTOS_UNICORE

using ParallelSliceFn = void (*)(void *ctx, int begin, int end);

enum SliceState : uint32_t {
    kSliceIdle = 0,
    kSliceReady = 1,
    kSliceClaimed = 2,
};

static ParallelSliceFn s_slice_fn = nullptr;
static void *s_slice_ctx = nullptr;
static std::atomic<uint32_t> s_slice_state{kSliceIdle};
static std::atomic<uint32_t> s_core0_helping{0};

IRAM_ATTR static void p4_parallel_runner(ParallelSliceFn slice_fn, void *ctx)
{
    if (slice_fn == nullptr) {
        return;
    }
    if (s_core0_helping.load(std::memory_order_acquire) == 0) {
        slice_fn(ctx, 0, 64);
        return;
    }

    /* Offer [32..64) to Core 0 BEFORE running [0..32) on Core 1 so both cores execute concurrently. */
    s_slice_fn = slice_fn;
    s_slice_ctx = ctx;
    s_slice_state.store(kSliceReady, std::memory_order_release);

    slice_fn(ctx, 0, 32);

    uint32_t expected = kSliceReady;
    if (s_slice_state.compare_exchange_strong(expected, kSliceIdle, std::memory_order_acq_rel)) {
        slice_fn(ctx, 32, 64);
        return;
    }
    while (s_slice_state.load(std::memory_order_acquire) != kSliceIdle) {
    }
}

IRAM_ATTR static void a2_lite_p4_slice_adapter(void *ctx, int begin, int end)
{
    auto *job = static_cast<nam::wavenet::a2_lite_p4::FrameJob *>(ctx);
    if (job->layer >= 0) {
        job->model->run_layer_frames(job->layer, job->cond, begin, end);
    } else {
        job->model->run_head_frames(job->head_out, begin, end);
    }
}

IRAM_ATTR static void parallel_dispatch(int begin, int end, void *ctx)
{
    auto *job = static_cast<nam::wavenet::a2_lite_p4::FrameJob *>(ctx);
    if (job == nullptr || job->model == nullptr) {
        return;
    }
    if ((end - begin) != 64) {
        a2_lite_p4_slice_adapter(ctx, begin, end);
        return;
    }
    p4_parallel_runner(a2_lite_p4_slice_adapter, ctx);
}

IRAM_ATTR static bool wait_stage_b_and_help(uint32_t budget_cycles)
{
    s_core0_helping.store(1, std::memory_order_release);
    const uint32_t start = esp_cpu_get_cycle_count();
    bool finished = false;
    while (true) {
        uint32_t expected = kSliceReady;
        if (s_slice_state.compare_exchange_weak(expected, kSliceClaimed, std::memory_order_acq_rel)) {
            ParallelSliceFn fn = s_slice_fn;
            void *ctx = s_slice_ctx;
            fn(ctx, 32, 64);
            s_slice_state.store(kSliceIdle, std::memory_order_release);
        }
        if (s_stage_b_done.load(std::memory_order_acquire) != 0) {
            finished = true;
            break;
        }
        if ((esp_cpu_get_cycle_count() - start) > budget_cycles) {
            break;
        }
    }
    s_core0_helping.store(0, std::memory_order_release);
    return finished;
}

#endif /* !CONFIG_FREERTOS_UNICORE */

void audio_task_set_input_gain_db(float db)
{
    s_gain_db_bits.store(float_to_bits(db), std::memory_order_relaxed);
    s_gain_bits.store(float_to_bits(nam_amp_db_to_linear(db)), std::memory_order_relaxed);
}

void audio_task_set_output_trim_db(float db)
{
    s_output_trim_db_bits.store(float_to_bits(db), std::memory_order_relaxed);
    refresh_output_gain_linear();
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
#ifdef CONFIG_ESP_NAM_NOISE_GATE
    s_gate_enabled.store(enabled ? 1u : 0u, std::memory_order_relaxed);
#else
    (void)enabled;
    s_gate_enabled.store(0u, std::memory_order_relaxed);
    s_gate_is_open.store(1u, std::memory_order_relaxed);
#endif
}

void audio_task_set_eq(int enabled, float bass_0_10, float mid_0_10, float treble_0_10)
{
    const float b = bass_0_10 < 0.0f ? 0.0f : (bass_0_10 > 10.0f ? 10.0f : bass_0_10);
    const float m = mid_0_10 < 0.0f ? 0.0f : (mid_0_10 > 10.0f ? 10.0f : mid_0_10);
    const float t = treble_0_10 < 0.0f ? 0.0f : (treble_0_10 > 10.0f ? 10.0f : treble_0_10);
    s_eq_bass_bits.store(float_to_bits(b), std::memory_order_relaxed);
    s_eq_mid_bits.store(float_to_bits(m), std::memory_order_relaxed);
    s_eq_treble_bits.store(float_to_bits(t), std::memory_order_relaxed);
#ifdef CONFIG_ESP_NAM_TONE_EQ
    s_eq_enabled.store(enabled ? 1u : 0u, std::memory_order_relaxed);
    s_eq_gen.fetch_add(1u, std::memory_order_release);
#else
    (void)enabled;
    s_eq_enabled.store(0u, std::memory_order_relaxed);
#endif
}

void audio_task_set_ir_enabled(int enabled)
{
#ifdef CONFIG_ESP_NAM_CAB_IR
    s_ir_enabled.store(enabled ? 1u : 0u, std::memory_order_relaxed);
#else
    (void)enabled;
    s_ir_enabled.store(0u, std::memory_order_relaxed);
#endif
}

void audio_task_set_input_route(int route)
{
    s_in_route_pref.store(sanitize_route_pref(route), std::memory_order_relaxed);
}

void audio_task_set_output_route(int route)
{
    s_out_route_pref.store(sanitize_route_pref(route), std::memory_order_relaxed);
}

void audio_task_set_usb_input_channel(int ch_1_based)
{
    const int ch = ch_1_based == 2 ? 2 : 1;
    s_usb_in_ch.store(ch, std::memory_order_relaxed);
    usb_audio_set_input_channel(ch);
}

void audio_task_set_usb_output_volume(int vol_0_100)
{
    const int vol = vol_0_100 < 0 ? 0 : (vol_0_100 > 100 ? 100 : vol_0_100);
    s_usb_out_vol.store(vol, std::memory_order_relaxed);
    usb_audio_set_output_volume(vol);
}

static void apply_post_eq_and_trim_f32(float *mono)
{
#ifdef CONFIG_ESP_NAM_TONE_EQ
    const bool eq_on = s_eq_enabled.load(std::memory_order_relaxed) != 0;
    if (s_tone_eq != nullptr) {
        const uint32_t gen = s_eq_gen.load(std::memory_order_acquire);
        if (gen != s_applied_eq_gen) {
            (void)tone_eq_set_dials(s_tone_eq, bits_to_float(s_eq_bass_bits.load(std::memory_order_relaxed)),
                                    bits_to_float(s_eq_mid_bits.load(std::memory_order_relaxed)),
                                    bits_to_float(s_eq_treble_bits.load(std::memory_order_relaxed)));
            s_applied_eq_gen = gen;
        }
        if (eq_on && !s_prev_eq_active) {
            tone_eq_reset(s_tone_eq);
        }
        if (eq_on) {
            tone_eq_process_f32(s_tone_eq, mono, kFrames);
        }
    }
    s_prev_eq_active = eq_on;
#endif

    const float trim_lin = bits_to_float(s_output_trim_lin_bits.load(std::memory_order_relaxed));
    for (int i = 0; i < kFrames; i++) {
        mono[i] *= trim_lin;
    }
}

void audio_task_reset_perf_stats(void)
{
    s_cycles_max.store(0, std::memory_order_relaxed);
    s_stage_a_mean.store(0, std::memory_order_relaxed);
    s_stage_b_mean.store(0, std::memory_order_relaxed);
    s_ir_cycles_mean.store(0, std::memory_order_relaxed);
    s_nam_blocks.store(0, std::memory_order_relaxed);
    s_nam_played.store(0, std::memory_order_relaxed);
    s_missed.store(0, std::memory_order_relaxed);
    s_reset_cycles.store(1, std::memory_order_release);
    usb_audio_reset_stats();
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
    out->ir_cycles = s_ir_cycles_mean.load(std::memory_order_relaxed);
    out->cycles_mean = out->stage_a_cycles > out->stage_b_cycles ? out->stage_a_cycles : out->stage_b_cycles;
    out->budget_cycles = s_budget;
    out->input_gain_db = bits_to_float(s_gain_db_bits.load(std::memory_order_relaxed));
    out->model_norm_db = bits_to_float(s_model_norm_db_bits.load(std::memory_order_relaxed));
    out->output_trim_db = bits_to_float(s_output_trim_db_bits.load(std::memory_order_relaxed));
    out->output_gain_db = out->model_norm_db + out->output_trim_db;
    out->input_peak_db = linear_to_dbfs(bits_to_float(s_in_peak_bits.load(std::memory_order_relaxed)));
    out->output_peak_db = linear_to_dbfs(bits_to_float(s_out_peak_bits.load(std::memory_order_relaxed)));
    out->gate_threshold_db = bits_to_float(s_gate_threshold_bits.load(std::memory_order_relaxed));
    out->gate_release_ms = bits_to_float(s_gate_release_ms_bits.load(std::memory_order_relaxed));
    out->gate_enabled = static_cast<int>(s_gate_enabled.load(std::memory_order_relaxed));
    out->gate_open = static_cast<int>(s_gate_is_open.load(std::memory_order_relaxed));
    out->eq_enabled = static_cast<int>(s_eq_enabled.load(std::memory_order_relaxed));
    out->eq_bass = bits_to_float(s_eq_bass_bits.load(std::memory_order_relaxed));
    out->eq_mid = bits_to_float(s_eq_mid_bits.load(std::memory_order_relaxed));
    out->eq_treble = bits_to_float(s_eq_treble_bits.load(std::memory_order_relaxed));
    out->ir_enabled = static_cast<int>(s_ir_enabled.load(std::memory_order_relaxed));
    out->output_ir = static_cast<int>(s_output_ir.load(std::memory_order_relaxed));
    out->bypass = static_cast<int>(s_bypass.load(std::memory_order_relaxed));
    out->output_nam = static_cast<int>(s_output_nam.load(std::memory_order_relaxed));

    const uint64_t wall = static_cast<uint64_t>(esp_timer_get_time());
    out->cpu0_busy_pct =
        busy_pct(static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(0)), s_idle0_origin, wall);
#if !CONFIG_FREERTOS_UNICORE
    out->cpu1_busy_pct =
        busy_pct(static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(1)), s_idle1_origin, wall);
#else
    out->cpu1_busy_pct = 0;
#endif

    const bool i2s_hw = (s_dev != nullptr);
    const int in_pref = static_cast<int>(s_in_route_pref.load(std::memory_order_relaxed));
    const int out_pref = static_cast<int>(s_out_route_pref.load(std::memory_order_relaxed));
    int eff_in = AUDIO_ROUTE_I2S;
    int eff_out = AUDIO_ROUTE_I2S;
    resolve_effective_routes(i2s_hw, in_pref, out_pref, &eff_in, &eff_out);
    out->i2s_available = i2s_hw ? 1 : 0;
    out->in_route_pref = in_pref;
    out->out_route_pref = out_pref;
    out->in_route_active = eff_in;
    out->out_route_active = eff_out;
    out->usb_in_ch = s_usb_in_ch.load(std::memory_order_relaxed);
    out->usb_out_vol = s_usb_out_vol.load(std::memory_order_relaxed);
}

static uint32_t execute_nam_and_ir_block(void)
{
    if (s_reset_cycles.exchange(0, std::memory_order_acq_rel) != 0) {
        s_cycles_sum = 0;
        s_cycles_count = 0;
#ifdef CONFIG_ESP_NAM_CAB_IR
        s_ir_cycles_sum = 0;
        s_ir_cycles_count = 0;
#endif
    }

    nam::DSP *dsp = s_dsp;
    uint32_t cycles = 0;
    if (dsp != nullptr) {
        const int rc = nam_amp_process_mono_f32(
            *dsp, s_job_in_f32, s_job_out_f32, kFrames, bits_to_float(s_gain_bits.load(std::memory_order_relaxed)),
            bits_to_float(s_model_norm_lin_bits.load(std::memory_order_relaxed)), &cycles);
        if (rc != 0) {
            s_io_errors.fetch_add(1, std::memory_order_relaxed);
            cycles = 0;
        }
    }

#ifdef CONFIG_ESP_NAM_CAB_IR
    cab_ir_t *ir = s_cab_ir;
    const bool ir_on = (ir != nullptr) && (s_ir_enabled.load(std::memory_order_relaxed) != 0);
    if (ir_on) {
        if (!s_prev_ir_active) {
            cab_ir_reset(ir);
        }
        const uint32_t ir_t0 = esp_cpu_get_cycle_count();
        cab_ir_process_f32(ir, s_job_out_f32, kFrames);
        const uint32_t ir_cyc = esp_cpu_get_cycle_count() - ir_t0;
        cycles += ir_cyc;
        s_ir_cycles_sum += ir_cyc;
        s_ir_cycles_count++;
        s_ir_cycles_mean.store(static_cast<uint32_t>(s_ir_cycles_sum / s_ir_cycles_count), std::memory_order_relaxed);
    } else {
        s_ir_cycles_mean.store(0, std::memory_order_relaxed);
    }
    s_prev_ir_active = ir_on;
#else
    s_ir_cycles_mean.store(0, std::memory_order_relaxed);
#endif

    note_max(cycles);
    s_cycles_sum += cycles;
    s_cycles_count++;
    s_stage_b_mean.store(static_cast<uint32_t>(s_cycles_sum / s_cycles_count), std::memory_order_relaxed);
    s_nam_blocks.fetch_add(1, std::memory_order_relaxed);
    return cycles;
}

#if !CONFIG_FREERTOS_UNICORE
static void stage_b_task(void *arg)
{
    (void)arg;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (s_fallback_job.load(std::memory_order_acquire) != 0) {
            const uint32_t cycles = execute_nam_and_ir_block();
            s_fallback_job.store(0, std::memory_order_release);
            s_stage_b_done.store(1, std::memory_order_release);

            /* Yield Core 1 after an over-budget block so LVGL (prio 6) and IDLE1 stay responsive. */
            if (cycles > s_wait_budget) {
                vTaskDelay(pdMS_TO_TICKS(2));
            }
            s_stage_b_busy.store(0, std::memory_order_release);
        }
    }
}
#endif /* !CONFIG_FREERTOS_UNICORE */

static void audio_task(void *arg)
{
    (void)arg;
    int16_t input[kSamples] = {};
    int16_t output[kSamples] = {};
    alignas(16) float mono_in[kFrames] = {};
    alignas(16) float mono_out[kFrames] = {};

    bool prev_use_i2s = (s_dev != nullptr);
    uint64_t pacer_next_us = 0;
    uint8_t pacer_mod3 = 0;
    int i2s_reenter_warmup = 0;

    s_idle0_origin = static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(0));
#if !CONFIG_FREERTOS_UNICORE
    s_idle1_origin = static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(1));
#endif
    s_wall_origin = static_cast<uint64_t>(esp_timer_get_time());
    s_origin_ready.store(1, std::memory_order_release);

    while (true) {
        const bool i2s_hw = (s_dev != nullptr);
        const int in_pref = static_cast<int>(s_in_route_pref.load(std::memory_order_relaxed));
        const int out_pref = static_cast<int>(s_out_route_pref.load(std::memory_order_relaxed));
        int eff_in = AUDIO_ROUTE_I2S;
        int eff_out = AUDIO_ROUTE_I2S;
        resolve_effective_routes(i2s_hw, in_pref, out_pref, &eff_in, &eff_out);
        const bool use_i2s = i2s_hw && (eff_in == AUDIO_ROUTE_I2S || eff_out == AUDIO_ROUTE_I2S);
        usb_audio_set_routing_active(eff_in == AUDIO_ROUTE_USB, eff_out == AUDIO_ROUTE_USB);

        if (use_i2s) {
            if (!prev_use_i2s) {
                if (s_pacer_timer != nullptr) {
                    (void)esp_timer_stop(s_pacer_timer);
                }
                (void)ulTaskNotifyTake(pdTRUE, 0);
                i2s_reenter_warmup = BOARD_AUDIO_DMA_DESC;
                prev_use_i2s = true;
            }
            if (esp_codec_dev_read(s_dev, input, sizeof(input)) != ESP_CODEC_DEV_OK) {
                s_io_errors.fetch_add(1, std::memory_order_relaxed);
                vTaskDelay(1);
                continue;
            }
            if (i2s_reenter_warmup > 0) {
                --i2s_reenter_warmup;
                memset(input, 0, sizeof(input));
            }
        } else {
            /* 1333 + 1333 + 1334 = 4000 us per 192 frames = exact 48,000.000 Hz when I2S is inactive/absent. */
            const uint64_t step_us = (pacer_mod3 == 2u) ? 1334ULL : 1333ULL;
            pacer_mod3 = (pacer_mod3 == 2u) ? 0u : static_cast<uint8_t>(pacer_mod3 + 1u);
            const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
            if (prev_use_i2s || pacer_next_us == 0 || now_us >= (pacer_next_us + 4000ULL)) {
                pacer_next_us = now_us + step_us;
            } else {
                pacer_next_us += step_us;
            }
            prev_use_i2s = false;
            if (now_us < pacer_next_us) {
                if (s_pacer_timer != nullptr && esp_timer_start_once(s_pacer_timer, pacer_next_us - now_us) == ESP_OK) {
                    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
                } else {
                    vTaskDelay(1);
                }
            }
        }

        if (eff_in == AUDIO_ROUTE_I2S) {
            usb_audio_discard_rx();
            if (i2s_hw) {
                for (int i = 0; i < kFrames; i++) {
                    mono_in[i] = static_cast<float>(input[i * 2]) * (1.0f / 32768.0f);
                }
            } else {
                memset(mono_in, 0, sizeof(mono_in));
            }
        } else {
            (void)usb_audio_read_rx_f32(mono_in, kFrames);
        }

        const bool bypass = s_bypass.load(std::memory_order_relaxed) != 0;
        const bool held = s_hold.load(std::memory_order_acquire) != 0;
        const bool run_dsp = s_dsp != nullptr && !bypass && !held;
        bool nam_ready = false;
        bool ir_ready = false;

        if (run_dsp) {
            s_stage_a_busy.store(1, std::memory_order_release);
            const uint32_t a_start = esp_cpu_get_cycle_count();
            memcpy(s_stage_in, mono_in, sizeof(s_stage_in));
#ifdef CONFIG_ESP_NAM_NOISE_GATE
            const bool gated = s_gate_enabled.load(std::memory_order_relaxed) != 0;
            if (gated) {
                gate_apply(s_stage_in, kFrames);
            } else {
                s_gate_is_open.store(1, std::memory_order_relaxed);
            }
#else
            const bool gated = false;
            s_gate_is_open.store(1, std::memory_order_relaxed);
#endif
            const uint32_t a_cycles = esp_cpu_get_cycle_count() - a_start;
            s_stage_a_mean.store(a_cycles, std::memory_order_relaxed);

#if !CONFIG_FREERTOS_UNICORE
            /* Submit to Stage B only if Core 1 is idle; never stall Core 0 past the block period. */
            if (s_stage_b_busy.load(std::memory_order_acquire) == 0) {
                memcpy(s_job_in_f32, s_stage_in, sizeof(s_job_in_f32));
                s_stage_b_done.store(0, std::memory_order_relaxed);
                s_fallback_job.store(1, std::memory_order_release);
                s_stage_b_busy.store(1, std::memory_order_release);
                xTaskNotifyGive(s_stage_b_task);

                if (wait_stage_b_and_help(s_wait_budget)) {
                    memcpy(mono_out, s_job_out_f32, sizeof(mono_out));
                    apply_post_eq_and_trim_f32(mono_out);
                    nam_ready = true;
#ifdef CONFIG_ESP_NAM_CAB_IR
                    ir_ready = (s_cab_ir != nullptr) && (s_ir_enabled.load(std::memory_order_relaxed) != 0);
#endif
                    s_nam_played.fetch_add(1, std::memory_order_relaxed);
                } else {
                    if (gated) {
                        const float in_gain = bits_to_float(s_gain_bits.load(std::memory_order_relaxed));
                        for (int i = 0; i < kFrames; i++) {
                            mono_out[i] = s_stage_in[i] * in_gain;
                        }
                        apply_post_eq_and_trim_f32(mono_out);
                    } else {
                        memcpy(mono_out, mono_in, sizeof(mono_out));
                    }
                    s_missed.fetch_add(1, std::memory_order_relaxed);
                }
            } else {
                if (gated) {
                    const float in_gain = bits_to_float(s_gain_bits.load(std::memory_order_relaxed));
                    for (int i = 0; i < kFrames; i++) {
                        mono_out[i] = s_stage_in[i] * in_gain;
                    }
                    apply_post_eq_and_trim_f32(mono_out);
                } else {
                    memcpy(mono_out, mono_in, sizeof(mono_out));
                }
                s_missed.fetch_add(1, std::memory_order_relaxed);
            }
#else
            /* Single-core SoC execution path. */
            s_stage_b_busy.store(1, std::memory_order_release);
            memcpy(s_job_in_f32, s_stage_in, sizeof(s_job_in_f32));
            const uint32_t cycles = execute_nam_and_ir_block();
            s_stage_b_busy.store(0, std::memory_order_release);
            memcpy(mono_out, s_job_out_f32, sizeof(mono_out));
            apply_post_eq_and_trim_f32(mono_out);
            nam_ready = true;
#ifdef CONFIG_ESP_NAM_CAB_IR
            ir_ready = (s_cab_ir != nullptr) && (s_ir_enabled.load(std::memory_order_relaxed) != 0);
#endif
            s_nam_played.fetch_add(1, std::memory_order_relaxed);
            if (cycles > s_wait_budget) {
                s_missed.fetch_add(1, std::memory_order_relaxed);
                vTaskDelay(1);
            }
#endif
            s_stage_a_busy.store(0, std::memory_order_release);
        } else if (!bypass && !held) {
            s_stage_a_busy.store(1, std::memory_order_release);
            const float in_gain = bits_to_float(s_gain_bits.load(std::memory_order_relaxed));
            memcpy(s_stage_in, mono_in, sizeof(s_stage_in));
#ifdef CONFIG_ESP_NAM_NOISE_GATE
            if (s_gate_enabled.load(std::memory_order_relaxed) != 0) {
                gate_apply(s_stage_in, kFrames);
            } else {
                s_gate_is_open.store(1, std::memory_order_relaxed);
            }
#else
            s_gate_is_open.store(1, std::memory_order_relaxed);
#endif
            for (int i = 0; i < kFrames; i++) {
                s_stage_in[i] *= in_gain;
            }
#ifdef CONFIG_ESP_NAM_CAB_IR
            cab_ir_t *ir = s_cab_ir;
            const bool ir_on = (ir != nullptr) && (s_ir_enabled.load(std::memory_order_relaxed) != 0);
            if (ir_on) {
                if (!s_prev_ir_active) {
                    cab_ir_reset(ir);
                }
                const uint32_t ir_t0 = esp_cpu_get_cycle_count();
                cab_ir_process_f32(ir, s_stage_in, kFrames);
                const uint32_t ir_cyc = esp_cpu_get_cycle_count() - ir_t0;
                s_ir_cycles_mean.store(ir_cyc, std::memory_order_relaxed);
                ir_ready = true;
            } else {
                s_ir_cycles_mean.store(0, std::memory_order_relaxed);
            }
            s_prev_ir_active = ir_on;
#else
            s_ir_cycles_mean.store(0, std::memory_order_relaxed);
#endif
            memcpy(mono_out, s_stage_in, sizeof(mono_out));
            apply_post_eq_and_trim_f32(mono_out);
            s_stage_a_busy.store(0, std::memory_order_release);
        } else {
#ifdef CONFIG_ESP_NAM_TONE_EQ
            s_prev_eq_active = false;
#endif
#ifdef CONFIG_ESP_NAM_CAB_IR
            s_prev_ir_active = false;
#endif
            s_gate_is_open.store(1, std::memory_order_relaxed);
            memcpy(mono_out, mono_in, sizeof(mono_out));
        }

        if (eff_out == AUDIO_ROUTE_I2S) {
            if (i2s_hw) {
                if ((bypass || held) && eff_in == AUDIO_ROUTE_I2S) {
                    copy_left_to_dual_mono(input, output);
                } else {
                    pack_mono(mono_out, output);
                }
                if (esp_codec_dev_write(s_dev, output, sizeof(output)) != ESP_CODEC_DEV_OK) {
                    s_io_errors.fetch_add(1, std::memory_order_relaxed);
                }
            }
        } else {
            usb_audio_write_tx_f32(mono_out, kFrames);
            /* Mute ES8388 DAC if I2S RX is pacing the loop. */
            if (use_i2s) {
                memset(output, 0, sizeof(output));
                if (esp_codec_dev_write(s_dev, output, sizeof(output)) != ESP_CODEC_DEV_OK) {
                    s_io_errors.fetch_add(1, std::memory_order_relaxed);
                }
            }
        }

        constexpr float kPeakDecay = 0.982f;
        const float in_blk = block_mono_peak_f32(mono_in, false);
        const float out_blk = block_mono_peak_f32(mono_out, true);
        const float in_decayed = s_in_peak_env * kPeakDecay;
        const float out_decayed = s_out_peak_env * kPeakDecay;
        s_in_peak_env = in_blk > in_decayed ? in_blk : in_decayed;
        s_out_peak_env = out_blk > out_decayed ? out_blk : out_decayed;
        s_in_peak_bits.store(float_to_bits(s_in_peak_env), std::memory_order_relaxed);
        s_out_peak_bits.store(float_to_bits(s_out_peak_env), std::memory_order_relaxed);

        s_blocks.fetch_add(1, std::memory_order_relaxed);
        s_output_nam.store(nam_ready ? 1u : 0u, std::memory_order_relaxed);
        s_output_ir.store(ir_ready ? 1u : 0u, std::memory_order_relaxed);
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

static void ensure_swap_mutex(void)
{
    if (s_swap_mutex == nullptr) {
        s_swap_mutex = xSemaphoreCreateMutex();
    }
}

void audio_task_start(esp_codec_dev_handle_t dev, nam::DSP *dsp, float model_norm_db)
{
    ensure_swap_mutex();
    s_dev = dev;
    s_dsp = dsp;
    s_model_norm_db_bits.store(float_to_bits(model_norm_db), std::memory_order_relaxed);
    refresh_output_gain_linear();

    const uint32_t cpu_hz = esp_clk_cpu_freq();
    s_budget = static_cast<uint32_t>((static_cast<uint64_t>(cpu_hz) * kFrames) / BOARD_AUDIO_SAMPLE_RATE_HZ);
    s_wait_budget = (s_budget * 15u) / 16u;
    audio_task_set_input_gain_db(0.0f);
    audio_task_set_output_trim_db(0.0f);
    audio_task_set_bypass(1);
    audio_task_set_gate(1, -60.0f, 120.0f);

#ifdef CONFIG_ESP_NAM_TONE_EQ
    if (s_tone_eq == nullptr) {
        if (tone_eq_open(BOARD_AUDIO_SAMPLE_RATE_HZ, &s_tone_eq) != ESP_OK) {
            ESP_LOGE(TAG, "tone_eq_open failed");
        }
    }
#endif

    if (s_pacer_timer == nullptr) {
        const esp_timer_create_args_t tcfg = {
            .callback = pacer_timer_isr,
            .arg = nullptr,
            .dispatch_method = ESP_TIMER_ISR,
            .name = "nam_pacer",
            .skip_unhandled_events = true,
        };
        if (esp_timer_create(&tcfg, &s_pacer_timer) != ESP_OK) {
            ESP_LOGE(TAG, "nam_pacer timer create failed");
        }
    }
    audio_task_set_eq(1, 5.0f, 5.0f, 5.0f);
    audio_task_set_ir_enabled(1);

#if !CONFIG_FREERTOS_UNICORE
    nam::namb_set_parallel_fn(parallel_dispatch);
#ifdef CONFIG_ESP_NAM_P4_PIE
    nam_p4_set_parallel_runner(p4_parallel_runner);
#endif
#ifdef CONFIG_ESP_NAM_CAB_IR
    cab_ir_set_parallel_runner(p4_parallel_runner);
#endif
#endif

    silence_idle_watchdog();

    const uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
#if !CONFIG_FREERTOS_UNICORE
    if (xTaskCreatePinnedToCoreWithCaps(stage_b_task, "nam_stage_b", 12288, nullptr, kStageBPriority, &s_stage_b_task, 1,
                                        caps) != pdPASS) {
        ESP_LOGE(TAG, "nam_stage_b create failed");
    }
#endif
    if (xTaskCreatePinnedToCoreWithCaps(audio_task, "audio_task", 8192, nullptr, kAudioPriority, &s_audio_task, 0,
                                        caps) != pdPASS) {
        ESP_LOGE(TAG, "audio_task create failed");
    }
#if !CONFIG_FREERTOS_UNICORE
    ESP_LOGI(TAG, "audio Core0 prio %u, stage B Core1 prio %u, budget %lu cycles (wait %lu)",
             static_cast<unsigned>(kAudioPriority), static_cast<unsigned>(kStageBPriority),
             static_cast<unsigned long>(s_budget), static_cast<unsigned long>(s_wait_budget));
#else
    ESP_LOGI(TAG, "audio unicore Core0 prio %u, budget %lu cycles",
             static_cast<unsigned>(kAudioPriority), static_cast<unsigned long>(s_budget));
#endif
}

bool audio_task_hold_nam(void)
{
    ensure_swap_mutex();
    xSemaphoreTake(s_swap_mutex, portMAX_DELAY);
    if (s_audio_task == nullptr) {
        return true;
    }
    s_hold.store(1, std::memory_order_release);
    const TickType_t start = xTaskGetTickCount();
    while (s_stage_a_busy.load(std::memory_order_acquire) != 0 || s_stage_b_busy.load(std::memory_order_acquire) != 0) {
        if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(2000)) {
            s_hold.store(0, std::memory_order_release);
            xSemaphoreGive(s_swap_mutex);
            return false;
        }
        vTaskDelay(1);
    }
    return true;
}

void audio_task_release_nam(nam::DSP *dsp, float model_norm_db)
{
    s_dsp = dsp;
#ifdef CONFIG_ESP_NAM_CAB_IR
    if (s_cab_ir != nullptr) {
        cab_ir_reset(s_cab_ir);
    }
#endif
    s_model_norm_db_bits.store(float_to_bits(model_norm_db), std::memory_order_relaxed);
    refresh_output_gain_linear();
    audio_task_reset_perf_stats();
    s_hold.store(0, std::memory_order_release);
    if (s_swap_mutex != nullptr) {
        xSemaphoreGive(s_swap_mutex);
    }
}

#ifdef CONFIG_ESP_NAM_CAB_IR
bool audio_task_swap_cab_ir(cab_ir_t *next_ir, cab_ir_t **prev_ir_out)
{
    if (!audio_task_hold_nam()) {
        return false;
    }
    cab_ir_t *prev = s_cab_ir;
    if (next_ir != nullptr) {
        cab_ir_reset(next_ir);
    }
    s_cab_ir = next_ir;
    s_prev_ir_active = false;
    audio_task_reset_perf_stats();
    s_hold.store(0, std::memory_order_release);
    if (s_swap_mutex != nullptr) {
        xSemaphoreGive(s_swap_mutex);
    }
    if (prev_ir_out != nullptr) {
        *prev_ir_out = prev;
    }
    return true;
}
#endif
