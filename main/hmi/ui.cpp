#include "hmi/ui.h"

#include "audio_task.h"
#include "board_audio.h"
#include "dsp_settings.h"
#include "esp_gsp_esp_lcd.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_private/esp_clk.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "hmi/display_init.h"
#include "hmi/ui_core.h"
#include "ir_store.h"
#include "model_store.h"
#include "remote_load.h"
#include "sdcard.h"
#include "sdkconfig.h"
#include "usb_audio.h"

#include <atomic>
#include <cstring>

static const char *TAG = "hmi_ui";

/* Keep GSP render task (prio 6) and HMI application worker (prio 5) above SD/model workers (3..4)
 * and strictly below USB (16..17) and real-time audio DSP tasks (19..22). */
static constexpr uint32_t kGspRenderTaskPrio = 6U;
static constexpr UBaseType_t kHmiWorkerPrio = 5U;
static constexpr BaseType_t kHmiWorkerCore = 0;
static constexpr uint32_t kHmiWorkerStackBytes = 8192U;
static constexpr int64_t kPeriodicIntervalUs = 33000LL;

static esp_gsp_handle_t s_ui = nullptr;
static ui_core_t *s_core = nullptr;
static TaskHandle_t s_worker_task = nullptr;
static std::atomic<bool> s_worker_stop{false};
static std::atomic<bool> s_worker_running{false};
static esp_gsp_err_t s_prepare_err = ESP_GSP_OK;

static int64_t be_now_us(void *ctx)
{
    (void)ctx;
    return esp_timer_get_time();
}

static void be_wake_worker(void *ctx)
{
    (void)ctx;
    TaskHandle_t t = s_worker_task;
    if (t != nullptr) {
        xTaskNotifyGive(t);
    }
}

static void be_get_dsp_stats(void *ctx, ui_dsp_stats_t *out)
{
    (void)ctx;
    if (out == nullptr) {
        return;
    }
    audio_task_stats st = {};
    audio_task_copy_stats(&st);
    out->nam_blocks = st.nam_blocks;
    out->nam_played = st.nam_played;
    out->missed = st.missed;
    out->io_errors = st.io_errors;
    out->cycles_max = st.cycles_max;
    out->cycles_mean = st.cycles_mean;
    out->budget_cycles = st.budget_cycles;
    out->ir_cycles = st.ir_cycles;
    out->cpu_hz = static_cast<uint32_t>(esp_clk_cpu_freq());
    out->input_gain_db = st.input_gain_db;
    out->output_trim_db = st.output_trim_db;
    out->output_gain_db = st.output_gain_db;
    out->input_peak_db = st.input_peak_db;
    out->output_peak_db = st.output_peak_db;
    out->gate_threshold_db = st.gate_threshold_db;
    out->gate_release_ms = st.gate_release_ms;
    out->gate_enabled = st.gate_enabled;
    out->gate_open = st.gate_open;
    out->eq_enabled = st.eq_enabled;
    out->eq_bass = st.eq_bass;
    out->eq_mid = st.eq_mid;
    out->eq_treble = st.eq_treble;
    out->ir_enabled = st.ir_enabled;
    out->bypass = st.bypass;
    out->output_nam = st.output_nam;
    out->cpu0_busy_pct = st.cpu0_busy_pct;
    out->cpu1_busy_pct = st.cpu1_busy_pct;
    out->i2s_available = st.i2s_available;
    out->in_route_pref = st.in_route_pref;
    out->out_route_pref = st.out_route_pref;
    out->in_route_active = st.in_route_active;
    out->out_route_active = st.out_route_active;
    out->usb_in_ch = st.usb_in_ch;
    out->usb_out_vol = st.usb_out_vol;
}

static void be_get_uac_status(void *ctx, ui_uac_status_t *out)
{
    (void)ctx;
    if (out == nullptr) {
        return;
    }
    memset(out, 0, sizeof(*out));
    uac_audio_status_t uac = {};
    usb_audio_get_status(&uac);

    out->rx.connected = uac.rx.connected;
    out->rx.streaming = uac.rx.streaming;
    out->rx.format_supported = uac.rx.format_supported;
    out->rx.high_speed = uac.rx.high_speed;
    out->rx.uac_version = uac.rx.uac_version;
    out->rx.channels = uac.rx.channels;
    out->rx.bit_resolution = uac.rx.bit_resolution;
    out->rx.subframe_size = uac.rx.subframe_size;
    out->rx.vid = uac.rx.vid;
    out->rx.pid = uac.rx.pid;
    snprintf(out->rx.product, sizeof(out->rx.product), "%s", uac.rx.product);
    out->rx.ring_fill_frames = uac.rx.ring_fill_frames;
    out->rx.underruns = uac.rx.underruns;
    out->rx.overruns = uac.rx.overruns;

    out->tx.connected = uac.tx.connected;
    out->tx.streaming = uac.tx.streaming;
    out->tx.format_supported = uac.tx.format_supported;
    out->tx.high_speed = uac.tx.high_speed;
    out->tx.uac_version = uac.tx.uac_version;
    out->tx.channels = uac.tx.channels;
    out->tx.bit_resolution = uac.tx.bit_resolution;
    out->tx.subframe_size = uac.tx.subframe_size;
    out->tx.vid = uac.tx.vid;
    out->tx.pid = uac.tx.pid;
    snprintf(out->tx.product, sizeof(out->tx.product), "%s", uac.tx.product);
    out->tx.ring_fill_frames = uac.tx.ring_fill_frames;
    out->tx.underruns = uac.tx.underruns;
    out->tx.overruns = uac.tx.overruns;
}

static void be_get_model_info(void *ctx, ui_model_info_t *out)
{
    (void)ctx;
    if (out == nullptr) {
        return;
    }
    memset(out, 0, sizeof(*out));
    model_store_info_t m = {};
    model_store_get_info(&m);
    out->loaded = m.loaded;
    out->loading = m.loading;
    out->has_error = m.has_error;
    out->is_slimmable = m.is_slimmable;
    out->from_p4cache = m.from_p4cache;
    out->pie_self_test_ok = m.pie_self_test_ok;
    out->pie_self_test_diff = m.pie_self_test_diff;
    out->loading_pct = m.loading_pct;
    out->channels = m.channels;
    out->slim_value = m.slim_value;
    out->rms_error = m.rms_error;
    snprintf(out->name, sizeof(out->name), "%s", m.name);
    snprintf(out->pending_name, sizeof(out->pending_name), "%s", m.pending_name);
    snprintf(out->loading_stage, sizeof(out->loading_stage), "%s", m.loading_stage);
    snprintf(out->error_msg, sizeof(out->error_msg), "%s", m.error_msg);
    snprintf(out->engine, sizeof(out->engine), "%s", m.engine);
}

static void be_get_ir_info(void *ctx, ui_ir_info_t *out)
{
    (void)ctx;
    if (out == nullptr) {
        return;
    }
    memset(out, 0, sizeof(*out));
    ir_store_info_t ir = {};
    ir_store_get_info(&ir);
    out->loaded = ir.loaded;
    out->loading = ir.loading;
    out->has_error = ir.has_error;
    out->resampled = ir.resampled;
    out->in_sram = ir.in_sram;
    out->self_test_ok = ir.self_test_ok;
    out->self_test_max_err = ir.self_test_max_err;
    out->active_taps = ir.active_taps;
    out->wav_sample_rate_hz = ir.wav_sample_rate_hz;
    snprintf(out->name, sizeof(out->name), "%s", ir.name);
    snprintf(out->pending_name, sizeof(out->pending_name), "%s", ir.pending_name);
    snprintf(out->error_msg, sizeof(out->error_msg), "%s", ir.error_msg);
}

static void be_get_sd_status(void *ctx, ui_sd_status_t *out)
{
    (void)ctx;
    if (out == nullptr) {
        return;
    }
    sdcard_status_t sd = {};
    sdcard_get_cached_status(&sd);
    out->mounted = sd.mounted;
    out->probing = sd.probing;
}

static void be_get_heap_info(void *ctx, ui_heap_info_t *out)
{
    (void)ctx;
    if (out == nullptr) {
        return;
    }
    out->internal_free_kb = static_cast<double>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)) / 1024.0;
    out->l2mem_dma_free_kb =
        static_cast<double>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT)) / 1024.0;
    out->psram_free_mb = static_cast<double>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)) / (1024.0 * 1024.0);
}

static void be_get_remote_status(void *ctx, ui_remote_status_t *out)
{
    (void)ctx;
    if (out == nullptr) {
        return;
    }
    static_assert(UI_REMOTE_LOG_LINES == REMOTE_LOAD_LOG_LINES, "Log line count mismatch");
    static_assert(UI_REMOTE_LOG_LEN == REMOTE_LOAD_LOG_LEN, "Log line length mismatch");
    remote_load_status_t rs = {};
    remote_load_get_status(&rs);
    out->active = rs.active;
    out->transitioning = rs.transitioning;
    out->open_auth = rs.open_auth;
    out->uploading = rs.uploading;
    out->calibrating = rs.calibrating;
    out->sd_mounted = rs.sd_mounted;
    out->sta_count = rs.sta_count;
    out->uploaded_count = rs.uploaded_count;
    out->upload_pct = rs.upload_pct;
    out->cal_pct = rs.cal_pct;
    out->log_count = rs.log_count;
    out->upload_rx_kb = rs.upload_rx_kb;
    out->upload_total_kb = rs.upload_total_kb;
    out->sd_free_mb = rs.sd_free_mb;
    snprintf(out->ssid, sizeof(out->ssid), "%s", rs.ssid);
    snprintf(out->password, sizeof(out->password), "%s", rs.password);
    snprintf(out->ip_addr, sizeof(out->ip_addr), "%s", rs.ip_addr);
    snprintf(out->target_model, sizeof(out->target_model), "%s", rs.target_model);
    snprintf(out->target_ir, sizeof(out->target_ir), "%s", rs.target_ir);
    snprintf(out->upload_name, sizeof(out->upload_name), "%s", rs.upload_name);
    snprintf(out->cal_stage, sizeof(out->cal_stage), "%s", rs.cal_stage);
    for (int i = 0; i < rs.log_count && i < UI_REMOTE_LOG_LINES; ++i) {
        memcpy(out->logs[i], rs.logs[i], sizeof(out->logs[0]));
    }
}

static uint32_t be_get_model_catalog_gen(void *ctx)
{
    (void)ctx;
    return model_store_get_catalog_gen();
}

static int be_get_model_files(void *ctx, ui_file_row_t *rows, int max_files, uint32_t *out_gen)
{
    (void)ctx;
    static_assert(UI_BACKEND_NAME_MAX == MODEL_STORE_NAME_MAX, "Filename max mismatch");
    static_assert(UI_BACKEND_MAX_FILES == MODEL_STORE_MAX_FILES, "Max files mismatch");
    return model_store_get_cached_files(rows, max_files, out_gen);
}

static uint32_t be_get_ir_catalog_gen(void *ctx)
{
    (void)ctx;
    return ir_store_get_catalog_gen();
}

static int be_get_ir_files(void *ctx, ui_file_row_t *rows, int max_files, uint32_t *out_gen)
{
    (void)ctx;
    static_assert(UI_BACKEND_NAME_MAX == IR_STORE_NAME_MAX, "IR filename max mismatch");
    static_assert(UI_BACKEND_MAX_FILES == IR_STORE_MAX_FILES, "IR max files mismatch");
    return ir_store_get_cached_files(rows, max_files, out_gen);
}

static void be_set_input_gain_db(void *ctx, float db)
{
    (void)ctx;
    audio_task_set_input_gain_db(db);
    dsp_settings_UpdateInputGain(db);
}

static void be_set_output_trim_db(void *ctx, float db)
{
    (void)ctx;
    audio_task_set_output_trim_db(db);
    dsp_settings_UpdateOutputTrim(db);
}

static void be_set_gate(void *ctx, int enabled, float threshold_db, float release_ms)
{
    (void)ctx;
    audio_task_set_gate(enabled, threshold_db, release_ms);
    dsp_settings_UpdateGate(enabled, threshold_db, release_ms);
}

static void be_set_eq(void *ctx, int enabled, float bass_0_10, float mid_0_10, float treble_0_10)
{
    (void)ctx;
    audio_task_set_eq(enabled, bass_0_10, mid_0_10, treble_0_10);
    dsp_settings_UpdateEq(enabled, bass_0_10, mid_0_10, treble_0_10);
}

static void be_set_bypass(void *ctx, int bypass)
{
    (void)ctx;
    audio_task_set_bypass(bypass);
}

static void be_set_ir_enabled(void *ctx, int enabled)
{
    (void)ctx;
    audio_task_set_ir_enabled(enabled);
    dsp_settings_UpdateIrEnabled(enabled);
}

static void be_set_routes(void *ctx, int in_route, int out_route)
{
    (void)ctx;
    audio_task_set_input_route(in_route);
    audio_task_set_output_route(out_route);
    dsp_settings_UpdateRoutes(in_route, out_route);
}

static void be_set_usb_in_ch(void *ctx, int ch_1_based)
{
    (void)ctx;
    audio_task_set_usb_input_channel(ch_1_based);
    dsp_settings_UpdateUsbChannel(ch_1_based);
}

static void be_reset_perf_stats(void *ctx)
{
    (void)ctx;
    audio_task_reset_perf_stats();
}

static void be_request_sd_refresh(void *ctx)
{
    (void)ctx;
    sdcard_request_refresh();
}

static void be_request_model_load(void *ctx, const char *name)
{
    (void)ctx;
    (void)model_store_request_load(name);
}

static void be_request_model_step(void *ctx, int delta)
{
    (void)ctx;
    (void)model_store_request_step(delta);
}

static void be_request_model_slim(void *ctx, float slim_value)
{
    (void)ctx;
    dsp_settings_UpdateSlim(slim_value);
    (void)model_store_request_slim(slim_value);
}

static void be_request_ir_load(void *ctx, const char *name)
{
    (void)ctx;
    (void)ir_store_request_load(name);
}

static void be_request_ir_step(void *ctx, int delta)
{
    (void)ctx;
    (void)ir_store_request_step(delta);
}

static void be_request_remote_mode(void *ctx, bool enable)
{
    (void)ctx;
    (void)remote_load_request(enable);
}

static const ui_backend_t kEsp32Backend = {
    .ctx = nullptr,
    .caps = {
#ifdef CONFIG_ESP_NAM_CODEC
        .has_codec = true,
#else
        .has_codec = false,
#endif
#ifdef CONFIG_ESP_NAM_USB_AUDIO
        .has_usb_audio = true,
#else
        .has_usb_audio = false,
#endif
#ifdef CONFIG_ESP_NAM_SDCARD
        .has_sdcard = true,
#else
        .has_sdcard = false,
#endif
#ifdef CONFIG_ESP_NAM_REMOTE_LOAD
        .has_remote_load = true,
#else
        .has_remote_load = false,
#endif
#ifdef CONFIG_ESP_NAM_NOISE_GATE
        .has_noise_gate = true,
#else
        .has_noise_gate = false,
#endif
#ifdef CONFIG_ESP_NAM_CAB_IR
        .has_cab_ir = true,
#else
        .has_cab_ir = false,
#endif
#ifdef CONFIG_ESP_NAM_TONE_EQ
        .has_tone_eq = true,
#else
        .has_tone_eq = false,
#endif
#ifdef CONFIG_ESP_NAM_CAB_IR
        .cab_ir_max_taps = CAB_IR_MAX_TAPS,
#else
        .cab_ir_max_taps = 0,
#endif
        .sample_rate_hz = BOARD_AUDIO_SAMPLE_RATE_HZ,
        .block_frames = BOARD_AUDIO_BLOCK_FRAMES,
    },
    .now_us = be_now_us,
    .wake_worker = be_wake_worker,
    .get_dsp_stats = be_get_dsp_stats,
    .get_uac_status = be_get_uac_status,
    .get_model_info = be_get_model_info,
    .get_ir_info = be_get_ir_info,
    .get_sd_status = be_get_sd_status,
    .get_heap_info = be_get_heap_info,
    .get_remote_status = be_get_remote_status,
    .get_model_catalog_gen = be_get_model_catalog_gen,
    .get_model_files = be_get_model_files,
    .get_ir_catalog_gen = be_get_ir_catalog_gen,
    .get_ir_files = be_get_ir_files,
    .set_input_gain_db = be_set_input_gain_db,
    .set_output_trim_db = be_set_output_trim_db,
    .set_gate = be_set_gate,
    .set_eq = be_set_eq,
    .set_bypass = be_set_bypass,
    .set_ir_enabled = be_set_ir_enabled,
    .set_routes = be_set_routes,
    .set_usb_in_ch = be_set_usb_in_ch,
    .reset_perf_stats = be_reset_perf_stats,
    .request_sd_refresh = be_request_sd_refresh,
    .request_model_load = be_request_model_load,
    .request_model_step = be_request_model_step,
    .request_model_slim = be_request_model_slim,
    .request_ir_load = be_request_ir_load,
    .request_ir_step = be_request_ir_step,
    .request_remote_mode = be_request_remote_mode,
};

static void ui_prepare_cb(esp_gsp_handle_t gsp, void *user_ctx)
{
    (void)user_ctx;
    s_prepare_err = ui_core_init(s_core, gsp, &kEsp32Backend);
}

static void hmi_worker_task(void *arg)
{
    (void)arg;
    int64_t next_periodic_us = esp_timer_get_time() + kPeriodicIntervalUs;

    while (!s_worker_stop.load(std::memory_order_acquire)) {
        const int64_t now_us = esp_timer_get_time();
        int64_t wait_us = next_periodic_us - now_us;
        if (wait_us > 0) {
            uint32_t wait_ms = static_cast<uint32_t>((wait_us + 999LL) / 1000LL);
            if (wait_ms < 1U) {
                wait_ms = 1U;
            }
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
        }
        if (s_worker_stop.load(std::memory_order_acquire)) {
            break;
        }

        const int64_t after_us = esp_timer_get_time();
        bool run_periodic = false;
        if (after_us >= next_periodic_us) {
            run_periodic = true;
            next_periodic_us = after_us + kPeriodicIntervalUs;
        }
        ui_core_service_step(s_core, run_periodic);
    }

    s_worker_task = nullptr;
    s_worker_running.store(false, std::memory_order_release);
    vTaskDelete(nullptr);
}

esp_err_t ui_start(void)
{
    if (s_ui != nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_display_present_target_config_t display = {};
    esp_lcd_touch_handle_t touch = nullptr;
    esp_err_t err = display_init(&display, &touch);
    if (err != ESP_OK) {
        return err;
    }

    void *mem = heap_caps_calloc(1, sizeof(ui_core_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (mem == nullptr) {
        mem = heap_caps_calloc(1, sizeof(ui_core_t), MALLOC_CAP_8BIT);
    }
    if (mem == nullptr) {
        return ESP_ERR_NO_MEM;
    }
    s_core = static_cast<ui_core_t *>(mem);

    esp_gsp_config_t app_cfg = ui_core_bundle_config();
    app_cfg.disable_swipe = true;

    esp_gsp_esp_lcd_config_t lcd_cfg = ESP_GSP_ESP_LCD_CONFIG_INIT();
    lcd_cfg.display = display;
    lcd_cfg.touch = touch;
    lcd_cfg.touch_input_mode = ESP_GSP_TOUCH_INPUT_POLLING;
    lcd_cfg.task_priority = kGspRenderTaskPrio;
    lcd_cfg.task_stack_psram = true;

    s_prepare_err = ESP_GSP_OK;
    err = esp_gsp_esp_lcd_start_prepared(&app_cfg, &lcd_cfg, ui_prepare_cb, nullptr, &s_ui);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_gsp_esp_lcd_start_prepared failed: %s", esp_err_to_name(err));
        heap_caps_free(s_core);
        s_core = nullptr;
        return err;
    }
    if (s_prepare_err != ESP_GSP_OK) {
        ESP_LOGW(TAG, "ui_core_init reported status 0x%x", static_cast<unsigned>(s_prepare_err));
    }

    display_backlight_enable();

    s_worker_stop.store(false, std::memory_order_relaxed);
    const uint32_t stack_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(
        hmi_worker_task, "hmi_worker", kHmiWorkerStackBytes, nullptr,
        kHmiWorkerPrio, &s_worker_task, kHmiWorkerCore, stack_caps);
    if (ok != pdPASS) {
        ok = xTaskCreatePinnedToCore(
            hmi_worker_task, "hmi_worker", kHmiWorkerStackBytes, nullptr,
            kHmiWorkerPrio, &s_worker_task, kHmiWorkerCore);
    }
    if (ok == pdPASS) {
        s_worker_running.store(true, std::memory_order_release);
    } else {
        ESP_LOGE(TAG, "Failed to spawn hmi_worker task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "ESP-GSP 1024x600 RGB565 active (render prio %lu PSRAM, hmi_worker prio %u Core %d)",
             static_cast<unsigned long>(kGspRenderTaskPrio), static_cast<unsigned>(kHmiWorkerPrio),
             static_cast<int>(kHmiWorkerCore));
    return ESP_OK;
}

esp_err_t ui_stop(void)
{
    if (s_ui == nullptr) {
        return ESP_OK;
    }

    /* 1. Stop external producers first (Contract 3): hmi_worker setter/Canvas task + gt911_poll touch task. */
    if (s_worker_running.load(std::memory_order_acquire)) {
        s_worker_stop.store(true, std::memory_order_release);
        TaskHandle_t t = s_worker_task;
        if (t != nullptr) {
            xTaskNotifyGive(t);
        }
        for (int i = 0; i < 100 && s_worker_running.load(std::memory_order_acquire); ++i) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    display_touch_stop();

    /* 2. Stop Canvas bindings, clear callbacks, and synchronize at explicit fence before freeing contexts. */
    if (s_core != nullptr) {
        ui_core_quiesce_for_stop(s_core);
    }
    (void)esp_gsp_flush(s_ui, 250U);

    /* 3. Stop ESP-GSP from application task context, retrying on ESP_GSP_ERR_TIMEOUT. */
    esp_gsp_err_t stop_err = ESP_GSP_ERR_TIMEOUT;
    for (int attempt = 0; attempt < 10; ++attempt) {
        stop_err = esp_gsp_stop(s_ui);
        if (stop_err != ESP_GSP_ERR_TIMEOUT) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    if (stop_err != ESP_GSP_OK) {
        ESP_LOGE(TAG, "esp_gsp_stop failed: 0x%x", static_cast<unsigned>(stop_err));
        return ESP_FAIL;
    }

    s_ui = nullptr;
    if (s_core != nullptr) {
        heap_caps_free(s_core);
        s_core = nullptr;
    }
    return ESP_OK;
}
