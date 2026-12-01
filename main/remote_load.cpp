#include "remote_load.h"

#ifdef CONFIG_ESP_NAM_REMOTE_LOAD

#include "audio_task.h"
#include "ir_store.h"
#include "model_store.h"
#include "nam_riscv.h"
#include "sdcard.h"
#include "web_loader.h"

#ifdef CONFIG_ESP_NAM_CAB_IR
#include "cab_ir.h"
#endif

#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <string>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>

static const char *TAG = "remote_load";

enum class RemoteCmd : uint8_t {
    None = 0,
    Enter,
    Exit,
};

static SemaphoreHandle_t s_lock = nullptr;
static SemaphoreHandle_t s_op_lock = nullptr;
static TaskHandle_t s_worker = nullptr;
static esp_netif_t *s_ap_netif = nullptr;
static web_loader_t *s_web = nullptr;
static bool s_wifi_inited = false;

static RemoteCmd s_pending_cmd = RemoteCmd::None;
static uint32_t s_cmd_seq = 0;
static uint32_t s_done_seq = 0;

static bool s_active = false;
static bool s_transitioning = false;
static int s_sta_count = 0;
static int s_uploaded_count = 0;
static int s_saved_bypass = 0;
static bool s_model_changed = false;
static bool s_ir_changed = false;
static int64_t s_session_t0_us = 0;

static char s_target_model[REMOTE_LOAD_NAME_MAX + 1] = "none";
static char s_target_ir[REMOTE_LOAD_NAME_MAX + 1] = "none";
static bool s_uploading = false;
static int s_upload_pct = 0;
static uint32_t s_upload_rx_kb = 0;
static uint32_t s_upload_total_kb = 0;
static char s_upload_name[REMOTE_LOAD_NAME_MAX + 1] = "";

static char s_logs[REMOTE_LOAD_LOG_LINES][REMOTE_LOAD_LOG_LEN] = {};
static int s_log_count = 0;

static void ensure_locks(void)
{
    if (s_lock == nullptr) {
        s_lock = xSemaphoreCreateMutex();
    }
    if (s_op_lock == nullptr) {
        s_op_lock = xSemaphoreCreateMutex();
    }
}

static void push_log_locked(const char *fmt, ...)
{
    char body[88];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);

    const int64_t now_us = esp_timer_get_time();
    const uint64_t elapsed_s =
        (s_session_t0_us > 0 && now_us > s_session_t0_us) ? static_cast<uint64_t>((now_us - s_session_t0_us) / 1000000LL)
                                                          : 0ULL;
    const unsigned long mm = static_cast<unsigned long>((elapsed_s / 60ULL) % 100ULL);
    const unsigned long ss = static_cast<unsigned long>(elapsed_s % 60ULL);

    char line[REMOTE_LOAD_LOG_LEN];
    snprintf(line, sizeof(line), "[%02lu:%02lu] %s", mm, ss, body);

    if (s_log_count < REMOTE_LOAD_LOG_LINES) {
        snprintf(s_logs[s_log_count], sizeof(s_logs[0]), "%s", line);
        s_log_count++;
    } else {
        for (int i = 1; i < REMOTE_LOAD_LOG_LINES; ++i) {
            memcpy(s_logs[i - 1], s_logs[i], sizeof(s_logs[0]));
        }
        snprintf(s_logs[REMOTE_LOAD_LOG_LINES - 1], sizeof(s_logs[0]), "%s", line);
    }
    ESP_LOGI(TAG, "%s", line);
}

static void push_log(const char *fmt, ...)
{
    ensure_locks();
    char body[88];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    push_log_locked("%s", body);
    xSemaphoreGive(s_lock);
}

static void json_escape(const char *src, char *dst, size_t cap)
{
    if (cap == 0) {
        return;
    }
    size_t pos = 0;
    if (src != nullptr) {
        for (const unsigned char *p = reinterpret_cast<const unsigned char *>(src); *p != '\0' && pos + 2 < cap; ++p) {
            if (*p == '"' || *p == '\\') {
                if (pos + 3 >= cap) {
                    break;
                }
                dst[pos++] = '\\';
                dst[pos++] = static_cast<char>(*p);
            } else if (*p >= 32U) {
                dst[pos++] = static_cast<char>(*p);
            }
        }
    }
    dst[pos] = '\0';
}

enum class UploadKind : uint8_t {
    Invalid = 0,
    NamJson,
    NambBin,
    WavIr,
};

static UploadKind classify_filename(const char *name)
{
    if (name == nullptr || name[0] == '\0' || name[0] == '.') {
        return UploadKind::Invalid;
    }
    const size_t len = strlen(name);
    if (len < 5 || len > REMOTE_LOAD_NAME_MAX) {
        return UploadKind::Invalid;
    }
    if (strchr(name, '/') != nullptr || strchr(name, '\\') != nullptr || strstr(name, "..") != nullptr) {
        return UploadKind::Invalid;
    }
    for (size_t i = 0; i < len; ++i) {
        const unsigned char c = static_cast<unsigned char>(name[i]);
        if (c < 32U || c == 127U) {
            return UploadKind::Invalid;
        }
    }
    const char *dot = strrchr(name, '.');
    if (dot == nullptr) {
        return UploadKind::Invalid;
    }
    if (strcasecmp(dot, ".nam") == 0) {
        return UploadKind::NamJson;
    }
    if (strcasecmp(dot, ".namb") == 0) {
        return UploadKind::NambBin;
    }
    if (strcasecmp(dot, ".wav") == 0) {
        return UploadKind::WavIr;
    }
    return UploadKind::Invalid;
}

static void on_precal_finished(void *ctx, const char *name, bool ok, int channels, float rms_error, const char *err_msg)
{
    (void)ctx;
    if (ok) {
        push_log("Cached %.28s (%dch %s, rms %.5f)", name, channels,
                 channels == NAM_RISCV_CHANNELS_LITE ? ".lite.p4cache" : ".p4cache", static_cast<double>(rms_error));
    } else {
        push_log("Cache skipped %.28s: %s", name, (err_msg && err_msg[0]) ? err_msg : "error");
    }
}

static void wifi_ap_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base != WIFI_EVENT) {
        return;
    }
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        const auto *ev = static_cast<const wifi_event_ap_staconnected_t *>(event_data);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_sta_count++;
        push_log_locked("Client " MACSTR " connected (%d active)", MAC2STR(ev->mac), s_sta_count);
        xSemaphoreGive(s_lock);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        const auto *ev = static_cast<const wifi_event_ap_stadisconnected_t *>(event_data);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_sta_count > 0) {
            s_sta_count--;
        }
        push_log_locked("Client " MACSTR " disconnected (%d active)", MAC2STR(ev->mac), s_sta_count);
        xSemaphoreGive(s_lock);
    }
}

static esp_err_t ensure_wifi_softap_started(void)
{
    if (!s_wifi_inited) {
        esp_err_t err = esp_netif_init();
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            return err;
        }
        err = esp_event_loop_create_default();
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            return err;
        }
        if (s_ap_netif == nullptr) {
            s_ap_netif = esp_netif_create_default_wifi_ap();
            if (s_ap_netif == nullptr) {
                return ESP_FAIL;
            }
            /* Omit Router (Option 3) and DNS (Option 6) so phones retain 4G/5G internet while on ESP-NAM. */
            (void)esp_netif_dhcps_stop(s_ap_netif);
            uint8_t offer = 0;
            (void)esp_netif_dhcps_option(s_ap_netif, ESP_NETIF_OP_SET, ESP_NETIF_ROUTER_SOLICITATION_ADDRESS, &offer,
                                         sizeof(offer));
            (void)esp_netif_dhcps_option(s_ap_netif, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &offer,
                                         sizeof(offer));
            (void)esp_netif_dhcps_start(s_ap_netif);
        }

        const wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
        err = esp_wifi_init(&wcfg);
        if (err != ESP_OK) {
            return err;
        }
        ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_ap_event_handler,
                                                            nullptr, nullptr));
        s_wifi_inited = true;
    }

    wifi_config_t ap_cfg = {};
    snprintf(reinterpret_cast<char *>(ap_cfg.ap.ssid), sizeof(ap_cfg.ap.ssid), "%s", CONFIG_ESP_NAM_WIFI_SSID);
    ap_cfg.ap.ssid_len = static_cast<uint8_t>(strlen(CONFIG_ESP_NAM_WIFI_SSID));
    ap_cfg.ap.channel = CONFIG_ESP_NAM_WIFI_CHANNEL;
    ap_cfg.ap.max_connection = 4;

    const size_t pass_len = strlen(CONFIG_ESP_NAM_WIFI_PASS);
    if (pass_len >= 8 && pass_len < sizeof(ap_cfg.ap.password)) {
        snprintf(reinterpret_cast<char *>(ap_cfg.ap.password), sizeof(ap_cfg.ap.password), "%s",
                 CONFIG_ESP_NAM_WIFI_PASS);
        ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
        ap_cfg.ap.pmf_cfg.required = false;
    } else {
        ap_cfg.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    const esp_err_t start_err = esp_wifi_start();
    if (start_err == ESP_OK) {
        (void)esp_wifi_set_ps(WIFI_PS_NONE);
    }
    return start_err;
}

static esp_err_t cb_get_status_json(void *ctx, char *buf, size_t cap)
{
    (void)ctx;
    remote_load_status_t st = {};
    remote_load_get_status(&st);

    char esc_model[192];
    char esc_ir[192];
    char esc_cal[128];
    json_escape(st.target_model, esc_model, sizeof(esc_model));
    json_escape(st.target_ir, esc_ir, sizeof(esc_ir));
    json_escape(st.cal_stage, esc_cal, sizeof(esc_cal));

    const int n = snprintf(buf, cap,
                           "{\"ok\":true,\"active\":%s,\"sd_mounted\":%s,\"sd_free_mb\":%.1f,"
                           "\"sta_count\":%d,\"uploaded_count\":%d,\"calibrating\":%s,"
                           "\"cal_stage\":\"%s\",\"target_model\":\"%s\",\"target_ir\":\"%s\"}",
                           st.active ? "true" : "false", st.sd_mounted ? "true" : "false", st.sd_free_mb, st.sta_count,
                           st.uploaded_count, st.calibrating ? "true" : "false", esc_cal, esc_model, esc_ir);
    return (n > 0 && static_cast<size_t>(n) < cap) ? ESP_OK : ESP_ERR_NO_MEM;
}

static esp_err_t cb_get_files_json(void *ctx, char *buf, size_t cap)
{
    (void)ctx;
    if (sdcard_mount() != ESP_OK) {
        return ESP_FAIL;
    }

    using NamRow = char[MODEL_STORE_NAME_MAX + 1];
    auto *nam_rows = static_cast<NamRow *>(
        heap_caps_calloc(MODEL_STORE_MAX_FILES, sizeof(NamRow), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (nam_rows == nullptr) {
        nam_rows = static_cast<NamRow *>(heap_caps_calloc(MODEL_STORE_MAX_FILES, sizeof(NamRow), MALLOC_CAP_8BIT));
    }
    if (nam_rows == nullptr) {
        return ESP_ERR_NO_MEM;
    }
    const int nam_cnt = model_store_scan_files(nam_rows, MODEL_STORE_MAX_FILES);

    size_t pos = 0;
    pos += static_cast<size_t>(snprintf(buf + pos, cap - pos, "{\"ok\":true,\"models\":["));
    for (int i = 0; i < nam_cnt && pos + 256 < cap; ++i) {
        const std::string full = std::string(SDCARD_MOUNT_POINT) + "/" + nam_rows[i];
        struct stat st = {};
        const unsigned long kb =
            (stat(full.c_str(), &st) == 0) ? static_cast<unsigned long>((st.st_size + 512) / 1024) : 0UL;
        struct stat cst = {};
        const bool has_cache = (stat((full + ".p4cache").c_str(), &cst) == 0) ||
                               (stat((full + ".lite.p4cache").c_str(), &cst) == 0);
        char esc[192];
        json_escape(nam_rows[i], esc, sizeof(esc));
        pos += static_cast<size_t>(snprintf(buf + pos, cap - pos, "%s{\"name\":\"%s\",\"kb\":%lu,\"cached\":%s}",
                                            i > 0 ? "," : "", esc, kb, has_cache ? "true" : "false"));
    }
    heap_caps_free(nam_rows);

    pos += static_cast<size_t>(snprintf(buf + pos, cap - pos, "],\"irs\":["));
#ifdef CONFIG_ESP_NAM_CAB_IR
    using IrRow = char[IR_STORE_NAME_MAX + 1];
    auto *ir_rows = static_cast<IrRow *>(
        heap_caps_calloc(IR_STORE_MAX_FILES, sizeof(IrRow), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (ir_rows == nullptr) {
        ir_rows = static_cast<IrRow *>(heap_caps_calloc(IR_STORE_MAX_FILES, sizeof(IrRow), MALLOC_CAP_8BIT));
    }
    if (ir_rows != nullptr) {
        const int ir_cnt = ir_store_scan_files(ir_rows, IR_STORE_MAX_FILES);
        for (int i = 0; i < ir_cnt && pos + 256 < cap; ++i) {
            const std::string full = std::string(SDCARD_MOUNT_POINT) + "/" + ir_rows[i];
            struct stat st = {};
            const unsigned long kb =
                (stat(full.c_str(), &st) == 0) ? static_cast<unsigned long>((st.st_size + 512) / 1024) : 0UL;
            char esc[192];
            json_escape(ir_rows[i], esc, sizeof(esc));
            pos += static_cast<size_t>(snprintf(buf + pos, cap - pos, "%s{\"name\":\"%s\",\"kb\":%lu,\"cached\":false}",
                                                i > 0 ? "," : "", esc, kb));
        }
        heap_caps_free(ir_rows);
    }
#endif
    pos += static_cast<size_t>(snprintf(buf + pos, cap - pos, "]}"));
    return (pos < cap) ? ESP_OK : ESP_ERR_NO_MEM;
}

static void cb_on_upload_progress(void *ctx, const char *filename, size_t received_bytes, size_t total_bytes)
{
    (void)ctx;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_uploading = (received_bytes < total_bytes);
    s_upload_rx_kb = static_cast<uint32_t>((received_bytes + 512U) / 1024U);
    s_upload_total_kb = static_cast<uint32_t>((total_bytes + 512U) / 1024U);
    s_upload_pct = (total_bytes > 0) ? static_cast<int>((received_bytes * 100ULL) / total_bytes) : 0;
    snprintf(s_upload_name, sizeof(s_upload_name), "%s", filename != nullptr ? filename : "");
    if (received_bytes == 0 && filename != nullptr) {
        push_log_locked("Receiving %.32s (%lu KB)...", filename, static_cast<unsigned long>(s_upload_total_kb));
    }
    xSemaphoreGive(s_lock);
}

static esp_err_t atomic_write_sdcard(const char *filename, const uint8_t *data, size_t size, bool is_model,
                                     char *err_out, size_t err_cap)
{
    if (sdcard_mount() != ESP_OK) {
        snprintf(err_out, err_cap, "MicroSD card not mounted");
        return ESP_FAIL;
    }

    const std::string tmp_path = std::string(SDCARD_MOUNT_POINT) + "/_upload.tmp";
    const std::string final_path = std::string(SDCARD_MOUNT_POINT) + "/" + filename;

    (void)unlink(tmp_path.c_str());
    FILE *fp = fopen(tmp_path.c_str(), "wb");
    if (fp == nullptr) {
        snprintf(err_out, err_cap, "Cannot open /sdcard/_upload.tmp for writing");
        return ESP_FAIL;
    }

    size_t written = 0;
    while (written < size) {
        const size_t chunk = (size - written > 32768U) ? 32768U : (size - written);
        const size_t nw = fwrite(data + written, 1, chunk, fp);
        if (nw != chunk) {
            fclose(fp);
            (void)unlink(tmp_path.c_str());
            snprintf(err_out, err_cap, "SD card write failed (disk full or card removed)");
            return ESP_FAIL;
        }
        written += nw;
    }
    fflush(fp);
    (void)fsync(fileno(fp));
    fclose(fp);

    if (is_model) {
        (void)unlink((final_path + ".p4cache").c_str());
        (void)unlink((final_path + ".lite.p4cache").c_str());
    }
    /* FatFs f_rename rejects existing destination paths with EEXIST; unlink before rename. */
    (void)unlink(final_path.c_str());
    if (rename(tmp_path.c_str(), final_path.c_str()) != 0) {
        (void)unlink(tmp_path.c_str());
        snprintf(err_out, err_cap, "Failed to finalize %s on /sdcard", filename);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t cb_commit_upload(void *ctx, const char *filename, const uint8_t *data, size_t size, bool activate,
                                  char *summary_out, size_t summary_cap, char *err_out, size_t err_cap)
{
    (void)ctx;
    const UploadKind kind = classify_filename(filename);
    if (kind == UploadKind::Invalid) {
        snprintf(err_out, err_cap, "Invalid filename (expected .nam, .namb, or .wav <= 127 chars)");
        push_log("Rejected invalid filename");
        return ESP_ERR_INVALID_ARG;
    }

    model_store_info_t minfo = {};
    model_store_get_info(&minfo);

    nam_riscv_meta_t nam_meta = {};
#ifdef CONFIG_ESP_NAM_CAB_IR
    cab_ir_meta_t ir_meta = {};
#endif

    if (kind == UploadKind::NamJson || kind == UploadKind::NambBin) {
        const esp_err_t vrc = nam_riscv_inspect_buffer(data, size, kind == UploadKind::NambBin, minfo.slim_value,
                                                       &nam_meta, err_out, err_cap);
        if (vrc != ESP_OK) {
            push_log("Rejected %.28s: %s", filename, err_out[0] ? err_out : "invalid NAM");
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_uploading = false;
            xSemaphoreGive(s_lock);
            return vrc;
        }
    } else {
#ifdef CONFIG_ESP_NAM_CAB_IR
        const esp_err_t vrc = cab_ir_inspect_wav_buffer(data, size, &ir_meta, err_out, err_cap);
        if (vrc != ESP_OK) {
            push_log("Rejected %.28s: %s", filename, err_out[0] ? err_out : "invalid WAV");
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_uploading = false;
            xSemaphoreGive(s_lock);
            return vrc;
        }
#else
        snprintf(err_out, err_cap, "Cabinet IR support disabled in firmware");
        return ESP_ERR_NOT_SUPPORTED;
#endif
    }

    const bool is_model = (kind == UploadKind::NamJson || kind == UploadKind::NambBin);
    const esp_err_t wrc = atomic_write_sdcard(filename, data, size, is_model, err_out, err_cap);
    if (wrc != ESP_OK) {
        push_log("SD error %.28s: %s", filename, err_out);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_uploading = false;
        xSemaphoreGive(s_lock);
        return wrc;
    }

    const unsigned long kb = static_cast<unsigned long>((size + 512U) / 1024U);
    if (is_model) {
        (void)model_store_scan_files(nullptr, 0);
        snprintf(summary_out, summary_cap, "Saved (%s %dch, %lu KB)", nam_meta.architecture, nam_meta.channels, kb);
    } else {
#ifdef CONFIG_ESP_NAM_CAB_IR
        (void)ir_store_scan_files(nullptr, 0);
        snprintf(summary_out, summary_cap, "Saved (%.0f Hz %dch WAV, %lu KB)", ir_meta.wav_sample_rate_hz,
                 ir_meta.wav_channels, kb);
#endif
    }
    sdcard_request_refresh();

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_uploading = false;
    s_uploaded_count++;
    if (activate) {
        if (is_model) {
            snprintf(s_target_model, sizeof(s_target_model), "%s", filename);
            s_model_changed = true;
        } else {
            snprintf(s_target_ir, sizeof(s_target_ir), "%s", filename);
            s_ir_changed = true;
        }
    }
    push_log_locked("Saved %.30s (%lu KB)%s", filename, kb, activate ? " [active]" : "");
    xSemaphoreGive(s_lock);

    if (is_model) {
        (void)model_store_request_precalibrate(filename, on_precal_finished, nullptr);
    }
    return ESP_OK;
}

static esp_err_t cb_select_active(void *ctx, const char *kind, const char *filename, char *err_out, size_t err_cap)
{
    (void)ctx;
    if (strcasecmp(kind, "model") == 0) {
        if (strcasecmp(filename, "none") != 0) {
            const UploadKind uk = classify_filename(filename);
            if (uk != UploadKind::NamJson && uk != UploadKind::NambBin) {
                snprintf(err_out, err_cap, "Invalid .nam/.namb filename");
                return ESP_ERR_INVALID_ARG;
            }
        }
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snprintf(s_target_model, sizeof(s_target_model), "%s", filename);
        s_model_changed = true;
        push_log_locked("Selected NAM: %.36s", filename);
        xSemaphoreGive(s_lock);
        return ESP_OK;
    }
    if (strcasecmp(kind, "ir") == 0) {
        if (strcasecmp(filename, "none") != 0 && classify_filename(filename) != UploadKind::WavIr) {
            snprintf(err_out, err_cap, "Invalid .wav filename");
            return ESP_ERR_INVALID_ARG;
        }
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snprintf(s_target_ir, sizeof(s_target_ir), "%s", filename);
        s_ir_changed = true;
        push_log_locked("Selected CAB: %.36s", filename);
        xSemaphoreGive(s_lock);
        return ESP_OK;
    }
    snprintf(err_out, err_cap, "Unknown kind (expected model or ir)");
    return ESP_ERR_INVALID_ARG;
}

static esp_err_t cb_delete_file(void *ctx, const char *filename, char *err_out, size_t err_cap)
{
    (void)ctx;
    const UploadKind uk = classify_filename(filename);
    if (uk == UploadKind::Invalid) {
        snprintf(err_out, err_cap, "Invalid filename");
        return ESP_ERR_INVALID_ARG;
    }
    if (sdcard_mount() != ESP_OK) {
        snprintf(err_out, err_cap, "MicroSD card not mounted");
        return ESP_FAIL;
    }

    const std::string full = std::string(SDCARD_MOUNT_POINT) + "/" + filename;
    if (unlink(full.c_str()) != 0) {
        snprintf(err_out, err_cap, "File not found on /sdcard");
        return ESP_FAIL;
    }
    if (uk == UploadKind::NamJson || uk == UploadKind::NambBin) {
        (void)unlink((full + ".p4cache").c_str());
        (void)unlink((full + ".lite.p4cache").c_str());
        (void)model_store_scan_files(nullptr, 0);
    } else {
#ifdef CONFIG_ESP_NAM_CAB_IR
        (void)ir_store_scan_files(nullptr, 0);
#endif
    }
    sdcard_request_refresh();

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (strcasecmp(s_target_model, filename) == 0) {
        snprintf(s_target_model, sizeof(s_target_model), "none");
        s_model_changed = true;
    }
    if (strcasecmp(s_target_ir, filename) == 0) {
        snprintf(s_target_ir, sizeof(s_target_ir), "none");
        s_ir_changed = true;
    }
    push_log_locked("Deleted %.38s", filename);
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

static void cb_request_exit(void *ctx)
{
    (void)ctx;
    (void)remote_load_request(false);
}

static void perform_enter_load_state(void)
{
    xSemaphoreTake(s_op_lock, portMAX_DELAY);
    if (s_active) {
        xSemaphoreGive(s_op_lock);
        return;
    }

    audio_task_stats ast = {};
    audio_task_copy_stats(&ast);
    const int prior_bypass = ast.bypass;

    char prior_ir[REMOTE_LOAD_NAME_MAX + 1] = "none";
#ifdef CONFIG_ESP_NAM_CAB_IR
    ir_store_info_t ir_info = {};
    ir_store_get_info(&ir_info);
    if (ir_info.loaded && ir_info.name[0] != '\0') {
        snprintf(prior_ir, sizeof(prior_ir), "%s", ir_info.name);
    }
#endif

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_transitioning = true;
    s_session_t0_us = esp_timer_get_time();
    s_log_count = 0;
    s_sta_count = 0;
    s_uploaded_count = 0;
    s_uploading = false;
    s_model_changed = false;
    s_ir_changed = false;
    s_saved_bypass = prior_bypass;
    snprintf(s_target_ir, sizeof(s_target_ir), "%s", prior_ir);
    push_log_locked("Entering Remote Load State (suspending NAM DSP)...");
    xSemaphoreGive(s_lock);

    char saved_model[REMOTE_LOAD_NAME_MAX + 1] = "none";
    (void)model_store_suspend_for_remote(saved_model, sizeof(saved_model));

    const size_t free_l2_kb = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT) / 1024U;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snprintf(s_target_model, sizeof(s_target_model), "%s", saved_model);
    push_log_locked("DSP paused (dry audio); L2MEM DMA %u KB free", static_cast<unsigned>(free_l2_kb));
    xSemaphoreGive(s_lock);

    const esp_err_t werr = ensure_wifi_softap_started();
    if (werr != ESP_OK) {
        push_log("SoftAP start failed (%s); restoring DSP", esp_err_to_name(werr));
        (void)model_store_resume_from_remote(saved_model, prior_bypass, true);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_active = false;
        s_transitioning = false;
        xSemaphoreGive(s_lock);
        xSemaphoreGive(s_op_lock);
        return;
    }

    const web_loader_cfg_t wl_cfg = {
        .user_ctx = nullptr,
        .max_upload_bytes = static_cast<size_t>(CONFIG_ESP_NAM_UPLOAD_MAX_KB) * 1024U,
        .server_port = 80,
        .get_status_json = cb_get_status_json,
        .get_files_json = cb_get_files_json,
        .on_upload_progress = cb_on_upload_progress,
        .commit_upload = cb_commit_upload,
        .select_active = cb_select_active,
        .delete_file = cb_delete_file,
        .request_exit = cb_request_exit,
    };
    const esp_err_t herr = web_loader_start(&wl_cfg, &s_web);
    if (herr != ESP_OK) {
        (void)esp_wifi_stop();
        push_log("HTTP server failed (%s); restoring DSP", esp_err_to_name(herr));
        (void)model_store_resume_from_remote(saved_model, prior_bypass, true);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_active = false;
        s_transitioning = false;
        xSemaphoreGive(s_lock);
        xSemaphoreGive(s_op_lock);
        return;
    }

    (void)sdcard_mount();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_active = true;
    s_transitioning = false;
    push_log_locked("SoftAP \"%s\" ch %d ready - open http://192.168.4.1", CONFIG_ESP_NAM_WIFI_SSID,
                    CONFIG_ESP_NAM_WIFI_CHANNEL);
    xSemaphoreGive(s_lock);
    xSemaphoreGive(s_op_lock);
}

static void perform_exit_load_state(bool wait_model_sync)
{
    xSemaphoreTake(s_op_lock, portMAX_DELAY);
    if (!s_active) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_transitioning = false;
        xSemaphoreGive(s_lock);
        xSemaphoreGive(s_op_lock);
        return;
    }

    char target_model[REMOTE_LOAD_NAME_MAX + 1] = "none";
    char target_ir[REMOTE_LOAD_NAME_MAX + 1] = "none";
    bool model_changed = false;
    bool ir_changed = false;
    int saved_bypass = 0;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_transitioning = true;
    snprintf(target_model, sizeof(target_model), "%s", s_target_model);
    snprintf(target_ir, sizeof(target_ir), "%s", s_target_ir);
    model_changed = s_model_changed;
    ir_changed = s_ir_changed;
    saved_bypass = s_saved_bypass;
    push_log_locked("Stopping HTTP server & ESP32-C6 SoftAP...");
    xSemaphoreGive(s_lock);

    model_store_drain_remote_precal();

    if (s_web != nullptr) {
        web_loader_stop(s_web);
        s_web = nullptr;
    }
    if (s_wifi_inited) {
        (void)esp_wifi_stop();
    }

#ifdef CONFIG_ESP_NAM_CAB_IR
    if (ir_changed) {
        if (wait_model_sync) {
            (void)ir_store_load(target_ir);
        } else {
            (void)ir_store_request_load(target_ir);
        }
        if (strcasecmp(target_ir, "none") != 0) {
            audio_task_set_ir_enabled(1);
        }
    }
#else
    (void)ir_changed;
    (void)target_ir;
#endif

    const int restore_bypass = model_changed ? 0 : saved_bypass;
    (void)model_store_resume_from_remote(target_model, restore_bypass, wait_model_sync);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_active = false;
    s_transitioning = false;
    s_uploading = false;
    s_sta_count = 0;
    push_log_locked("Exited Remote Load State; resumed \"%s\"", target_model);
    xSemaphoreGive(s_lock);
    xSemaphoreGive(s_op_lock);
}

static void remote_worker_task(void *arg)
{
    (void)arg;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        while (true) {
            RemoteCmd cmd = RemoteCmd::None;
            uint32_t seq = 0;

            xSemaphoreTake(s_lock, portMAX_DELAY);
            cmd = s_pending_cmd;
            seq = s_cmd_seq;
            s_pending_cmd = RemoteCmd::None;
            xSemaphoreGive(s_lock);

            if (cmd == RemoteCmd::None) {
                break;
            }
            if (cmd == RemoteCmd::Enter) {
                perform_enter_load_state();
            } else if (cmd == RemoteCmd::Exit) {
                perform_exit_load_state(false);
            }

            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (seq > s_done_seq) {
                s_done_seq = seq;
            }
            xSemaphoreGive(s_lock);
        }
    }
}

void remote_load_init(void)
{
    ensure_locks();
    if (s_worker == nullptr) {
        const uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
        if (xTaskCreatePinnedToCoreWithCaps(remote_worker_task, "remote_worker", 16384, nullptr, 3, &s_worker, 0,
                                            caps) != pdPASS) {
            xTaskCreatePinnedToCore(remote_worker_task, "remote_worker", 10240, nullptr, 3, &s_worker, 0);
        }
    }
}

void remote_load_get_status(remote_load_status_t *out)
{
    if (out == nullptr) {
        return;
    }
    ensure_locks();
    memset(out, 0, sizeof(*out));

    sdcard_status_t sd = {};
    sdcard_get_cached_status(&sd);

    model_store_info_t minfo = {};
    model_store_get_info(&minfo);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    out->active = s_active;
    out->transitioning = s_transitioning;
    out->open_auth = (strlen(CONFIG_ESP_NAM_WIFI_PASS) < 8);
    out->uploading = s_uploading;
    out->sd_mounted = sd.mounted;
    out->sd_free_mb = static_cast<double>(sd.free_bytes) / (1024.0 * 1024.0);
    out->sta_count = s_sta_count;
    out->uploaded_count = s_uploaded_count;
    out->upload_pct = s_upload_pct;
    out->upload_rx_kb = s_upload_rx_kb;
    out->upload_total_kb = s_upload_total_kb;
    snprintf(out->ssid, sizeof(out->ssid), "%s", CONFIG_ESP_NAM_WIFI_SSID);
    snprintf(out->password, sizeof(out->password), "%s", out->open_auth ? "" : CONFIG_ESP_NAM_WIFI_PASS);
    snprintf(out->ip_addr, sizeof(out->ip_addr), "192.168.4.1");
    snprintf(out->target_model, sizeof(out->target_model), "%s", s_target_model);
    snprintf(out->target_ir, sizeof(out->target_ir), "%s", s_target_ir);
    snprintf(out->upload_name, sizeof(out->upload_name), "%s", s_upload_name);

    if (s_active && minfo.loading) {
        out->calibrating = true;
        out->cal_pct = minfo.loading_pct;
        snprintf(out->cal_stage, sizeof(out->cal_stage), "%s", minfo.loading_stage);
    }

    out->log_count = s_log_count;
    for (int i = 0; i < s_log_count; ++i) {
        memcpy(out->logs[i], s_logs[i], sizeof(out->logs[0]));
    }
    xSemaphoreGive(s_lock);
}

bool remote_load_is_active(void)
{
    ensure_locks();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const bool act = s_active || s_transitioning;
    xSemaphoreGive(s_lock);
    return act;
}

esp_err_t remote_load_request(bool enable)
{
    ensure_locks();
    if (s_worker == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_pending_cmd = enable ? RemoteCmd::Enter : RemoteCmd::Exit;
    s_transitioning = true;
    s_cmd_seq++;
    xSemaphoreGive(s_lock);

    xTaskNotifyGive(s_worker);
    return ESP_OK;
}

int remote_load_set_sync(bool enable)
{
    ensure_locks();
    if (enable) {
        perform_enter_load_state();
    } else {
        perform_exit_load_state(true);
    }
    return remote_load_console_status();
}

int remote_load_console_status(void)
{
    remote_load_status_t st = {};
    remote_load_get_status(&st);

    printf("remote_load %d%s\n", st.active ? 1 : 0, st.transitioning ? " (transitioning)" : "");
    if (st.active) {
        printf("  ssid \"%s\" (%s%s) | url http://%s\n", st.ssid, st.open_auth ? "open" : "wpa2: ",
               st.open_auth ? "" : st.password, st.ip_addr);
        printf("  clients %d | uploaded %d | sd_free_mb %.1f\n", st.sta_count, st.uploaded_count, st.sd_free_mb);
        printf("  resume_model %s | resume_ir %s\n", st.target_model, st.target_ir);
        if (st.uploading) {
            printf("  uploading %s (%lu / %lu KB, %d%%)\n", st.upload_name, static_cast<unsigned long>(st.upload_rx_kb),
                   static_cast<unsigned long>(st.upload_total_kb), st.upload_pct);
        } else if (st.calibrating) {
            printf("  calibrating %s\n", st.cal_stage);
        }
    }
    for (int i = 0; i < st.log_count; ++i) {
        printf("  %s\n", st.logs[i]);
    }
    return 0;
}

#endif /* CONFIG_ESP_NAM_REMOTE_LOAD */
