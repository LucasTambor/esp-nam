#include "dsp_settings.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#include <math.h>
#include <stdint.h>

static const char *TAG = "dsp_settings";
static const char *kNamespace = "nam";

static SemaphoreHandle_t s_lock = NULL;
static TaskHandle_t s_flush_task = NULL;
static dsp_settings_t s_cur = {
    .input_gain_db = 0.0f,
    .output_trim_db = 0.0f,
    .gate_threshold_db = -60.0f,
    .gate_release_ms = 120.0f,
    .gate_enabled = 1,
    .slim_value = 1.0f,
    .eq_enabled = 1,
    .eq_bass = 5.0f,
    .eq_mid = 5.0f,
    .eq_treble = 5.0f,
    .ir_enabled = 1,
    .in_route = 0,
    .out_route = 0,
    .usb_in_ch = 1,
    .usb_out_vol = 85,
};

static float clampf_range(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static int clampi_range(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static void flush_worker(void *arg)
{
    (void)arg;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        /* Coalesce rapid knob drags into a single NVS commit after 400 ms idle. */
        do {
            vTaskDelay(pdMS_TO_TICKS(400));
        } while (ulTaskNotifyTake(pdTRUE, 0) > 0);

        xSemaphoreTake(s_lock, portMAX_DELAY);
        const dsp_settings_t snap = s_cur;
        xSemaphoreGive(s_lock);

        nvs_handle_t h;
        if (nvs_open(kNamespace, NVS_READWRITE, &h) != ESP_OK) {
            ESP_LOGW(TAG, "nvs open failed");
            continue;
        }
        (void)nvs_set_i32(h, "in_gain_t", (int32_t)lroundf(snap.input_gain_db * 10.0f));
        (void)nvs_set_i32(h, "out_trim_t", (int32_t)lroundf(snap.output_trim_db * 10.0f));
        (void)nvs_set_i32(h, "gate_thr_t", (int32_t)lroundf(snap.gate_threshold_db * 10.0f));
        (void)nvs_set_i32(h, "gate_rel_ms", (int32_t)lroundf(snap.gate_release_ms));
        (void)nvs_set_u8(h, "gate_en", snap.gate_enabled ? 1u : 0u);
        (void)nvs_set_u8(h, "slim_v5", (uint8_t)lroundf(clampf_range(snap.slim_value, 0.0f, 1.0f) * 100.0f));
        (void)nvs_set_u8(h, "eq_en", snap.eq_enabled ? 1u : 0u);
        (void)nvs_set_i32(h, "eq_bass_t", (int32_t)lroundf(snap.eq_bass * 10.0f));
        (void)nvs_set_i32(h, "eq_mid_t", (int32_t)lroundf(snap.eq_mid * 10.0f));
        (void)nvs_set_i32(h, "eq_treb_t", (int32_t)lroundf(snap.eq_treble * 10.0f));
        (void)nvs_set_u8(h, "ir_en", snap.ir_enabled ? 1u : 0u);
        (void)nvs_set_u8(h, "in_route", snap.in_route ? 1u : 0u);
        (void)nvs_set_u8(h, "out_route", snap.out_route ? 1u : 0u);
        (void)nvs_set_u8(h, "usb_in_ch", (uint8_t)clampi_range(snap.usb_in_ch, 1, 2));
        (void)nvs_set_u8(h, "usb_vol", (uint8_t)clampi_range(snap.usb_out_vol, 0, 100));
        (void)nvs_commit(h);
        nvs_close(h);
    }
}

void dsp_settings_init(dsp_settings_t *out_initial)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }

    nvs_handle_t h;
    if (nvs_open(kNamespace, NVS_READONLY, &h) == ESP_OK) {
        int32_t v32 = 0;
        uint8_t v8 = 0;
        if (nvs_get_i32(h, "in_gain_t", &v32) == ESP_OK) {
            s_cur.input_gain_db = clampf_range((float)v32 * 0.1f, -20.0f, 20.0f);
        }
        if (nvs_get_i32(h, "out_trim_t", &v32) == ESP_OK) {
            s_cur.output_trim_db = clampf_range((float)v32 * 0.1f, -20.0f, 20.0f);
        }
        if (nvs_get_i32(h, "gate_thr_t", &v32) == ESP_OK) {
            s_cur.gate_threshold_db = clampf_range((float)v32 * 0.1f, -80.0f, -20.0f);
        }
        if (nvs_get_i32(h, "gate_rel_ms", &v32) == ESP_OK) {
            s_cur.gate_release_ms = clampf_range((float)v32, 20.0f, 500.0f);
        }
        if (nvs_get_u8(h, "gate_en", &v8) == ESP_OK) {
            s_cur.gate_enabled = v8 ? 1 : 0;
        }
        if (nvs_get_u8(h, "slim_v5", &v8) == ESP_OK && v8 <= 100) {
            s_cur.slim_value = (float)v8 * 0.01f;
        }
        if (nvs_get_u8(h, "eq_en", &v8) == ESP_OK) {
            s_cur.eq_enabled = v8 ? 1 : 0;
        }
        if (nvs_get_i32(h, "eq_bass_t", &v32) == ESP_OK) {
            s_cur.eq_bass = clampf_range((float)v32 * 0.1f, 0.0f, 10.0f);
        }
        if (nvs_get_i32(h, "eq_mid_t", &v32) == ESP_OK) {
            s_cur.eq_mid = clampf_range((float)v32 * 0.1f, 0.0f, 10.0f);
        }
        if (nvs_get_i32(h, "eq_treb_t", &v32) == ESP_OK) {
            s_cur.eq_treble = clampf_range((float)v32 * 0.1f, 0.0f, 10.0f);
        }
        if (nvs_get_u8(h, "ir_en", &v8) == ESP_OK) {
            s_cur.ir_enabled = v8 ? 1 : 0;
        }
        if (nvs_get_u8(h, "in_route", &v8) == ESP_OK) {
            s_cur.in_route = v8 ? 1 : 0;
        }
        if (nvs_get_u8(h, "out_route", &v8) == ESP_OK) {
            s_cur.out_route = v8 ? 1 : 0;
        }
        if (nvs_get_u8(h, "usb_in_ch", &v8) == ESP_OK && (v8 == 1 || v8 == 2)) {
            s_cur.usb_in_ch = (int)v8;
        }
        if (nvs_get_u8(h, "usb_vol", &v8) == ESP_OK && v8 <= 100) {
            s_cur.usb_out_vol = (int)v8;
        }
        nvs_close(h);
    }

    if (out_initial != NULL) {
        *out_initial = s_cur;
    }

    if (s_flush_task == NULL) {
        xTaskCreatePinnedToCore(flush_worker, "nvs_flush", 3072, NULL, 1, &s_flush_task, 0);
    }
}

static void notify_flush(void)
{
    if (s_flush_task != NULL) {
        xTaskNotifyGive(s_flush_task);
    }
}

void dsp_settings_UpdateInputGain(float db)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cur.input_gain_db = clampf_range(db, -20.0f, 20.0f);
    xSemaphoreGive(s_lock);
    notify_flush();
}

void dsp_settings_UpdateOutputTrim(float db)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cur.output_trim_db = clampf_range(db, -20.0f, 20.0f);
    xSemaphoreGive(s_lock);
    notify_flush();
}

void dsp_settings_UpdateGate(int enabled, float threshold_db, float release_ms)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cur.gate_enabled = enabled ? 1 : 0;
    s_cur.gate_threshold_db = clampf_range(threshold_db, -80.0f, -20.0f);
    s_cur.gate_release_ms = clampf_range(release_ms, 20.0f, 500.0f);
    xSemaphoreGive(s_lock);
    notify_flush();
}

void dsp_settings_UpdateSlim(float slim_value)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cur.slim_value = clampf_range(slim_value, 0.0f, 1.0f);
    xSemaphoreGive(s_lock);
    notify_flush();
}

void dsp_settings_UpdateEq(int enabled, float bass_0_10, float mid_0_10, float treble_0_10)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cur.eq_enabled = enabled ? 1 : 0;
    s_cur.eq_bass = clampf_range(bass_0_10, 0.0f, 10.0f);
    s_cur.eq_mid = clampf_range(mid_0_10, 0.0f, 10.0f);
    s_cur.eq_treble = clampf_range(treble_0_10, 0.0f, 10.0f);
    xSemaphoreGive(s_lock);
    notify_flush();
}

void dsp_settings_UpdateIrEnabled(int enabled)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cur.ir_enabled = enabled ? 1 : 0;
    xSemaphoreGive(s_lock);
    notify_flush();
}

void dsp_settings_UpdateRoutes(int in_route, int out_route)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cur.in_route = in_route ? 1 : 0;
    s_cur.out_route = out_route ? 1 : 0;
    xSemaphoreGive(s_lock);
    notify_flush();
}

void dsp_settings_UpdateUsbChannel(int ch_1_based)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cur.usb_in_ch = clampi_range(ch_1_based, 1, 2);
    xSemaphoreGive(s_lock);
    notify_flush();
}

void dsp_settings_UpdateUsbVolume(int vol_0_100)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cur.usb_out_vol = clampi_range(vol_0_100, 0, 100);
    xSemaphoreGive(s_lock);
    notify_flush();
}
