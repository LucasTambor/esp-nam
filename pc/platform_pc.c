#define _POSIX_C_SOURCE 200809L

#include "gsp_sim_bridge.h"
#include "hmi/ui_core.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static const char *const kMockNamFiles[] = {
    "5150 Block Letter Lead.nam",
    "Deluxe Reverb 1965 Clean.nam",
    "Dumble ODS-100 Overdrive.nam",
    "Ecstasy 101B Blue.nam",
    "Friedman BE-100 Brown Eye.nam",
    "JCM800 2203 Crunch.namb",
    "Mesa Mark IIC+ Lead.nam",
    "Vox AC30 Top Boost.nam",
};
#define MOCK_NAM_COUNT ((int)(sizeof(kMockNamFiles) / sizeof(kMockNamFiles[0])))

static const char *const kMockIrFiles[] = {
    "1x12 Fender Jensen P12R Ribbon.wav",
    "2x12 Vox Celestion Alnico Blue.wav",
    "4x12 Marshall 1960A Greenback M160.wav",
    "4x12 Mesa Oversize V30 SM57+R121.wav",
    "TF ORANGE 4X12 V30 017 TUBE 3 - Enhanced.wav",
    "Zickos 2x12 Studio Vintage 44k1.wav",
};
#define MOCK_IR_COUNT ((int)(sizeof(kMockIrFiles) / sizeof(kMockIrFiles[0])))

typedef struct {
    ui_dsp_stats_t dsp;
    ui_uac_status_t uac;
    ui_model_info_t model;
    ui_ir_info_t ir;
    ui_remote_status_t remote;
    int saved_nam_idx;
    uint32_t model_gen;
    uint32_t ir_gen;
    int active_nam_idx;
    int active_ir_idx;
    double phase;
} pc_mock_state_t;

static pc_mock_state_t s_mock;
static ui_core_t s_core;
static void *s_timer = NULL;
static int64_t s_last_periodic_us = 0;

static int64_t pc_now_us(void *ctx)
{
    (void)ctx;
    struct timespec ts = {0, 0};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + (int64_t)(ts.tv_nsec / 1000L);
}

static void pc_sync_derived_dsp(pc_mock_state_t *m)
{
    const float norm_db = m->model.loaded ? -6.4f : 0.0f;
    m->dsp.output_gain_db = norm_db + m->dsp.output_trim_db;
    m->dsp.output_nam = (!m->dsp.bypass && m->model.loaded) ? 1 : 0;
    if (m->model.loaded) {
        m->dsp.cycles_mean = (m->model.channels == 3) ? 196874U : 454623U;
        m->dsp.cycles_max = (m->model.channels == 3) ? 207200U : 472800U;
        m->dsp.cpu0_busy_pct = (m->model.channels == 3) ? 28 : 54;
        m->dsp.cpu1_busy_pct = (m->model.channels == 3) ? 34 : 78;
    } else {
        m->dsp.cycles_mean = 24800U;
        m->dsp.cycles_max = 31200U;
        m->dsp.cpu0_busy_pct = 11;
        m->dsp.cpu1_busy_pct = 4;
    }
    m->dsp.ir_cycles = (m->ir.loaded && m->dsp.ir_enabled) ? 47900U : 0U;
}

static void pc_select_nam_index(pc_mock_state_t *m, int idx)
{
    if (idx < 0 || idx >= MOCK_NAM_COUNT) {
        m->active_nam_idx = -1;
        m->model.loaded = false;
        m->model.loading = false;
        m->model.has_error = false;
        snprintf(m->model.name, sizeof(m->model.name), "none");
        pc_sync_derived_dsp(m);
        return;
    }
    m->active_nam_idx = idx;
    m->model.loaded = true;
    m->model.loading = false;
    m->model.has_error = false;
    m->model.is_slimmable = (idx != 5);
    m->model.from_p4cache = true;
    m->model.channels = (m->model.is_slimmable && m->model.slim_value < 0.5f) ? 3 : 8;
    m->model.rms_error = (m->model.channels == 3) ? 0.000067f : 0.000164f;
    snprintf(m->model.name, sizeof(m->model.name), "%s", kMockNamFiles[idx]);
    snprintf(m->model.engine, sizeof(m->model.engine), "NAM-RISCV PIE %dch", m->model.channels);
    pc_sync_derived_dsp(m);
}

static void pc_select_ir_index(pc_mock_state_t *m, int idx)
{
    if (idx < 0 || idx >= MOCK_IR_COUNT) {
        m->active_ir_idx = -1;
        m->ir.loaded = false;
        m->ir.loading = false;
        m->ir.has_error = false;
        snprintf(m->ir.name, sizeof(m->ir.name), "none");
        pc_sync_derived_dsp(m);
        return;
    }
    m->active_ir_idx = idx;
    m->ir.loaded = true;
    m->ir.loading = false;
    m->ir.has_error = false;
    m->ir.in_sram = true;
    m->ir.active_taps = 1024U;
    m->ir.resampled = (idx == 5);
    m->ir.wav_sample_rate_hz = (idx == 5) ? 44100.0 : 48000.0;
    snprintf(m->ir.name, sizeof(m->ir.name), "%s", kMockIrFiles[idx]);
    pc_sync_derived_dsp(m);
}

static void pc_get_dsp_stats(void *ctx, ui_dsp_stats_t *out)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    m->phase += 0.14;
    const float env = (float)(0.5 + 0.5 * sin(m->phase) * cos(m->phase * 0.37));
    m->dsp.input_peak_db = -34.0f + 22.0f * env + m->dsp.input_gain_db * 0.3f;
    if (m->dsp.input_peak_db > -0.5f) {
        m->dsp.input_peak_db = -0.5f;
    }
    m->dsp.gate_open = (!m->dsp.gate_enabled || m->dsp.input_peak_db >= m->dsp.gate_threshold_db) ? 1 : 0;
    if (m->dsp.gate_enabled && !m->dsp.gate_open) {
        m->dsp.output_peak_db = -96.0f;
    } else {
        m->dsp.output_peak_db = m->dsp.input_peak_db + (m->dsp.bypass ? 0.0f : 6.5f) + m->dsp.output_trim_db * 0.5f;
        if (m->dsp.output_peak_db > -0.2f) {
            m->dsp.output_peak_db = -0.2f;
        }
    }
    m->dsp.nam_blocks += 25U;
    if (!m->dsp.bypass && m->model.loaded) {
        m->dsp.nam_played += 25U;
    }
    *out = m->dsp;
}

static void pc_get_uac_status(void *ctx, ui_uac_status_t *out)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    *out = m->uac;
}

static void pc_get_model_info(void *ctx, ui_model_info_t *out)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    *out = m->model;
}

static void pc_get_ir_info(void *ctx, ui_ir_info_t *out)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    *out = m->ir;
}

static void pc_get_sd_status(void *ctx, ui_sd_status_t *out)
{
    (void)ctx;
    out->mounted = true;
    out->probing = false;
}

static void pc_get_heap_info(void *ctx, ui_heap_info_t *out)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    out->internal_free_kb = (m->model.loaded && m->model.channels == 8) ? 96.0 : 189.6;
    out->l2mem_dma_free_kb = (m->model.loaded && m->model.channels == 8) ? 58.4 : 147.2;
    out->psram_free_mb = 27.1;
}

static void pc_get_remote_status(void *ctx, ui_remote_status_t *out)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    *out = m->remote;
}

static uint32_t pc_get_model_catalog_gen(void *ctx)
{
    return ((pc_mock_state_t *)ctx)->model_gen;
}

static int pc_get_model_files(void *ctx, ui_file_row_t *rows, int max_files, uint32_t *out_gen)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    if (out_gen != NULL) {
        *out_gen = m->model_gen;
    }
    const int n = (MOCK_NAM_COUNT < max_files) ? MOCK_NAM_COUNT : max_files;
    for (int i = 0; i < n; ++i) {
        snprintf(rows[i], sizeof(rows[i]), "%s", kMockNamFiles[i]);
    }
    return n;
}

static uint32_t pc_get_ir_catalog_gen(void *ctx)
{
    return ((pc_mock_state_t *)ctx)->ir_gen;
}

static int pc_get_ir_files(void *ctx, ui_file_row_t *rows, int max_files, uint32_t *out_gen)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    if (out_gen != NULL) {
        *out_gen = m->ir_gen;
    }
    const int n = (MOCK_IR_COUNT < max_files) ? MOCK_IR_COUNT : max_files;
    for (int i = 0; i < n; ++i) {
        snprintf(rows[i], sizeof(rows[i]), "%s", kMockIrFiles[i]);
    }
    return n;
}

static void pc_set_input_gain_db(void *ctx, float db) { ((pc_mock_state_t *)ctx)->dsp.input_gain_db = db; }
static void pc_set_output_trim_db(void *ctx, float db)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    m->dsp.output_trim_db = db;
    pc_sync_derived_dsp(m);
}
static void pc_set_gate(void *ctx, int en, float thr, float rel)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    m->dsp.gate_enabled = en;
    m->dsp.gate_threshold_db = thr;
    m->dsp.gate_release_ms = rel;
}
static void pc_set_eq(void *ctx, int en, float b, float mid, float t)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    m->dsp.eq_enabled = en;
    m->dsp.eq_bass = b;
    m->dsp.eq_mid = mid;
    m->dsp.eq_treble = t;
}
static void pc_set_bypass(void *ctx, int bypass)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    m->dsp.bypass = bypass;
    pc_sync_derived_dsp(m);
}
static void pc_set_ir_enabled(void *ctx, int en)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    m->dsp.ir_enabled = en;
    pc_sync_derived_dsp(m);
}
static void pc_set_routes(void *ctx, int in_r, int out_r)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    m->dsp.in_route_pref = in_r;
    m->dsp.out_route_pref = out_r;
    m->dsp.in_route_active = in_r;
    m->dsp.out_route_active = out_r;
}
static void pc_set_usb_in_ch(void *ctx, int ch) { ((pc_mock_state_t *)ctx)->dsp.usb_in_ch = ch; }
static void pc_reset_perf_stats(void *ctx)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    m->dsp.nam_blocks = 0U;
    m->dsp.nam_played = 0U;
    m->dsp.missed = 0U;
    m->dsp.io_errors = 0U;
}
static void pc_request_sd_refresh(void *ctx)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    m->model_gen++;
    m->ir_gen++;
}
static void pc_request_model_load(void *ctx, const char *name)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    if (name == NULL || strcmp(name, "none") == 0) {
        pc_select_nam_index(m, -1);
        return;
    }
    for (int i = 0; i < MOCK_NAM_COUNT; ++i) {
        if (strcmp(name, kMockNamFiles[i]) == 0) {
            pc_select_nam_index(m, i);
            return;
        }
    }
}
static void pc_request_model_step(void *ctx, int delta)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    int next = m->active_nam_idx + delta;
    if (next < 0) {
        next = MOCK_NAM_COUNT - 1;
    } else if (next >= MOCK_NAM_COUNT) {
        next = 0;
    }
    pc_select_nam_index(m, next);
}
static void pc_request_model_slim(void *ctx, float slim)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    m->model.slim_value = slim;
    if (m->active_nam_idx >= 0) {
        pc_select_nam_index(m, m->active_nam_idx);
    }
}
static void pc_request_ir_load(void *ctx, const char *name)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    if (name == NULL || strcmp(name, "none") == 0) {
        pc_select_ir_index(m, -1);
        return;
    }
    for (int i = 0; i < MOCK_IR_COUNT; ++i) {
        if (strcmp(name, kMockIrFiles[i]) == 0) {
            pc_select_ir_index(m, i);
            return;
        }
    }
}
static void pc_request_ir_step(void *ctx, int delta)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    int next = m->active_ir_idx + delta;
    if (next < 0) {
        next = MOCK_IR_COUNT - 1;
    } else if (next >= MOCK_IR_COUNT) {
        next = 0;
    }
    pc_select_ir_index(m, next);
}

static void pc_request_remote_mode(void *ctx, bool enable)
{
    pc_mock_state_t *m = (pc_mock_state_t *)ctx;
    if (enable && !m->remote.active) {
        m->saved_nam_idx = m->active_nam_idx;
        snprintf(m->remote.target_model, sizeof(m->remote.target_model), "%s", m->model.name);
        snprintf(m->remote.target_ir, sizeof(m->remote.target_ir), "%s", m->ir.name);
        pc_select_nam_index(m, -1);
        m->dsp.bypass = 1;
        pc_sync_derived_dsp(m);

        m->remote.active = true;
        m->remote.transitioning = false;
        m->remote.open_auth = true;
        m->remote.sd_mounted = true;
        m->remote.sd_free_mb = 14820.4;
        m->remote.sta_count = 1;
        m->remote.uploaded_count = 2;
        snprintf(m->remote.ssid, sizeof(m->remote.ssid), "ESP-NAM");
        snprintf(m->remote.ip_addr, sizeof(m->remote.ip_addr), "192.168.4.1");
        m->remote.log_count = 5;
        snprintf(m->remote.logs[0], sizeof(m->remote.logs[0]),
                 "[00:01] DSP paused (dry audio); L2MEM DMA 216 KB free");
        snprintf(m->remote.logs[1], sizeof(m->remote.logs[1]),
                 "[00:02] SoftAP \"ESP-NAM\" ch 6 ready - open http://192.168.4.1");
        snprintf(m->remote.logs[2], sizeof(m->remote.logs[2]),
                 "[00:11] Client 94:b8:6d:12:34:56 connected (1 active)");
        snprintf(m->remote.logs[3], sizeof(m->remote.logs[3]),
                 "[00:16] Saved Friedman BE-100 Brown Eye.nam (264 KB) [active]");
        snprintf(m->remote.logs[4], sizeof(m->remote.logs[4]),
                 "[00:18] Cached Friedman BE-100 Brown Eye.nam (8ch .p4cache, rms 0.00016)");
        snprintf(m->remote.target_model, sizeof(m->remote.target_model), "Friedman BE-100 Brown Eye.nam");
    } else if (!enable && m->remote.active) {
        m->remote.active = false;
        m->remote.transitioning = false;
        m->dsp.bypass = 0;
        pc_select_nam_index(m, 4); /* Friedman BE-100 Brown Eye.nam */
    }
}

static const ui_backend_t kPcBackend = {
    .ctx = &s_mock,
    .caps = {
        .has_codec = true,
        .has_usb_audio = true,
        .has_sdcard = true,
        .has_remote_load = true,
        .has_noise_gate = true,
        .has_cab_ir = true,
        .has_tone_eq = true,
        .cab_ir_max_taps = 1024,
        .sample_rate_hz = 48000U,
        .block_frames = 64U,
    },
    .now_us = pc_now_us,
    .wake_worker = NULL,
    .get_dsp_stats = pc_get_dsp_stats,
    .get_uac_status = pc_get_uac_status,
    .get_model_info = pc_get_model_info,
    .get_ir_info = pc_get_ir_info,
    .get_sd_status = pc_get_sd_status,
    .get_heap_info = pc_get_heap_info,
    .get_remote_status = pc_get_remote_status,
    .get_model_catalog_gen = pc_get_model_catalog_gen,
    .get_model_files = pc_get_model_files,
    .get_ir_catalog_gen = pc_get_ir_catalog_gen,
    .get_ir_files = pc_get_ir_files,
    .set_input_gain_db = pc_set_input_gain_db,
    .set_output_trim_db = pc_set_output_trim_db,
    .set_gate = pc_set_gate,
    .set_eq = pc_set_eq,
    .set_bypass = pc_set_bypass,
    .set_ir_enabled = pc_set_ir_enabled,
    .set_routes = pc_set_routes,
    .set_usb_in_ch = pc_set_usb_in_ch,
    .reset_perf_stats = pc_reset_perf_stats,
    .request_sd_refresh = pc_request_sd_refresh,
    .request_model_load = pc_request_model_load,
    .request_model_step = pc_request_model_step,
    .request_model_slim = pc_request_model_slim,
    .request_ir_load = pc_request_ir_load,
    .request_ir_step = pc_request_ir_step,
    .request_remote_mode = pc_request_remote_mode,
};

static void pc_service_timer_cb(esp_gsp_handle_t ui, void *user_ctx)
{
    (void)ui;
    ui_core_t *core = (ui_core_t *)user_ctx;
    const int64_t now_us = pc_now_us(NULL);
    bool run_periodic = false;
    if ((now_us - s_last_periodic_us) >= 33000LL) {
        s_last_periodic_us = now_us;
        run_periodic = true;
    }
    ui_core_service_step(core, run_periodic);
}

esp_gsp_err_t gsp_bridge_app_init(esp_gsp_handle_t ui)
{
    memset(&s_mock, 0, sizeof(s_mock));
    s_mock.dsp.budget_cycles = 533333U;
    s_mock.dsp.cpu_hz = 400000000U;
    s_mock.dsp.input_gain_db = 0.0f;
    s_mock.dsp.output_trim_db = 0.0f;
    s_mock.dsp.gate_threshold_db = -60.0f;
    s_mock.dsp.gate_release_ms = 120.0f;
    s_mock.dsp.gate_enabled = 1;
    s_mock.dsp.gate_open = 1;
    s_mock.dsp.eq_enabled = 1;
    s_mock.dsp.eq_bass = 5.5f;
    s_mock.dsp.eq_mid = 5.0f;
    s_mock.dsp.eq_treble = 6.0f;
    s_mock.dsp.ir_enabled = 1;
    s_mock.dsp.bypass = 0;
    s_mock.dsp.i2s_available = 1;
    s_mock.dsp.in_route_pref = UI_ROUTE_I2S;
    s_mock.dsp.out_route_pref = UI_ROUTE_I2S;
    s_mock.dsp.in_route_active = UI_ROUTE_I2S;
    s_mock.dsp.out_route_active = UI_ROUTE_I2S;
    s_mock.dsp.usb_in_ch = 1;
    s_mock.dsp.usb_out_vol = 100;

    s_mock.uac.rx.connected = true;
    s_mock.uac.rx.streaming = true;
    s_mock.uac.rx.format_supported = true;
    s_mock.uac.rx.high_speed = false;
    s_mock.uac.rx.uac_version = 2U;
    s_mock.uac.rx.channels = 2U;
    s_mock.uac.rx.bit_resolution = 24U;
    s_mock.uac.rx.subframe_size = 3U;
    s_mock.uac.rx.vid = 0x303AU;
    s_mock.uac.rx.pid = 0x4020U;
    snprintf(s_mock.uac.rx.product, sizeof(s_mock.uac.rx.product), "CoreS3 UAC2 Audio Link");
    s_mock.uac.rx.ring_fill_frames = 256U;
    s_mock.uac.tx = s_mock.uac.rx;

    s_mock.model.pie_self_test_ok = true;
    s_mock.model.pie_self_test_diff = 0;
    s_mock.model.slim_value = 1.0f;
    s_mock.ir.self_test_ok = true;
    s_mock.ir.self_test_max_err = 0.000001f;
    s_mock.model_gen = 1U;
    s_mock.ir_gen = 1U;

    pc_select_nam_index(&s_mock, 3); /* Ecstasy 101B Blue.nam */
    pc_select_ir_index(&s_mock, 4);  /* TF ORANGE 4X12 V30 017 TUBE 3 - Enhanced.wav */

    esp_gsp_err_t err = ui_core_init(&s_core, ui, &kPcBackend);
    if (err != ESP_GSP_OK) {
        return err;
    }

    s_last_periodic_us = pc_now_us(NULL);
    ui_core_service_step(&s_core, true);

    s_timer = esp_gsp_timer_create(ui, 16U, pc_service_timer_cb, &s_core);
    return (s_timer != NULL) ? ESP_GSP_OK : ESP_GSP_ERR_NO_MEM;
}

void gsp_bridge_app_deinit(esp_gsp_handle_t ui)
{
    /* sim_bridge settles callbacks with GSP mutations disabled before deinit (docs/en/reference/simulator.md):
     * release only local PC timer/mock state without calling esp_gsp_flush() or esp_gsp_stop(). */
    if (s_timer != NULL && ui != NULL) {
        (void)esp_gsp_timer_delete(ui, s_timer);
        s_timer = NULL;
    }
}
