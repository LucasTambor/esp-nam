#include "ir_store.h"

#include "audio_task.h"
#include "board_audio.h"
#include "cab_ir.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "sdcard.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <memory>
#include <string>
#include <strings.h>
#include <sys/stat.h>
#include <vector>

static const char *TAG = "ir_store";
static constexpr const char *kNvsNamespace = "nam";
static constexpr const char *kNvsKey = "ir";

enum class IrReqKind : uint8_t {
    None = 0,
    RestoreNvs,
    LoadByName,
    StepDelta,
};

using IrFileRow = char[IR_STORE_NAME_MAX + 1];

static IrFileRow *alloc_ir_file_table(void)
{
    void *p = heap_caps_calloc(IR_STORE_MAX_FILES, sizeof(IrFileRow), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p == nullptr) {
        p = heap_caps_calloc(IR_STORE_MAX_FILES, sizeof(IrFileRow), MALLOC_CAP_8BIT);
    }
    return static_cast<IrFileRow *>(p);
}

struct IrHeapDeleter {
    void operator()(IrFileRow *p) const
    {
        if (p != nullptr) {
            heap_caps_free(p);
        }
    }
};

using TempIrFiles = std::unique_ptr<IrFileRow[], IrHeapDeleter>;

static SemaphoreHandle_t s_lock = nullptr;
static SemaphoreHandle_t s_catalog_lock = nullptr;
static TaskHandle_t s_worker_task = nullptr;
static cab_ir_t *s_live_ir = nullptr;
static ir_store_info_t s_info = {};
static IrFileRow *s_catalog_files = nullptr;
static int s_catalog_count = -2;
static uint32_t s_catalog_gen = 0;

static IrReqKind s_req_kind = IrReqKind::None;
static char s_req_name[IR_STORE_NAME_MAX + 1] = "";
static int s_req_delta = 0;
static uint32_t s_req_seq = 0;
static uint32_t s_done_seq = 0;

static void ensure_lock(void)
{
    if (s_catalog_lock == nullptr) {
        s_catalog_lock = xSemaphoreCreateMutex();
    }
    if (s_catalog_files == nullptr) {
        s_catalog_files = alloc_ir_file_table();
    }
    if (s_lock == nullptr) {
        s_lock = xSemaphoreCreateMutex();
        std::snprintf(s_info.name, sizeof(s_info.name), "none");
    }
}

static bool valid_wav_filename(const char *name)
{
    if (name == nullptr || name[0] == '\0' || name[0] == '.') {
        return false;
    }
    const size_t len = std::strlen(name);
    if (len < 5 || len > IR_STORE_NAME_MAX) {
        return false;
    }
    if (std::strchr(name, '/') != nullptr || std::strchr(name, '\\') != nullptr) {
        return false;
    }
    return strcasecmp(name + len - 4, ".wav") == 0;
}

static void nvs_write_ir(const char *name)
{
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    if (name == nullptr || name[0] == '\0' || strcasecmp(name, "none") == 0) {
        (void)nvs_erase_key(h, kNvsKey);
    } else {
        (void)nvs_set_str(h, kNvsKey, name);
    }
    (void)nvs_commit(h);
    nvs_close(h);
}

static bool nvs_read_ir(char *out, size_t out_len)
{
    if (out == nullptr || out_len == 0) {
        return false;
    }
    out[0] = '\0';
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t len = out_len;
    const esp_err_t err = nvs_get_str(h, kNvsKey, out, &len);
    nvs_close(h);
    return (err == ESP_OK && out[0] != '\0');
}

int ir_store_scan_files(char names[][IR_STORE_NAME_MAX + 1], int max_files)
{
    ensure_lock();
    if (sdcard_mount() != ESP_OK) {
        ir_store_mark_sd_absent();
        return -1;
    }

    DIR *dir = opendir(SDCARD_MOUNT_POINT);
    if (dir == nullptr) {
        ir_store_mark_sd_absent();
        return -1;
    }

    std::vector<std::string> found;
    struct dirent *entry = nullptr;
    while ((entry = readdir(dir)) != nullptr) {
        if (!valid_wav_filename(entry->d_name)) {
            continue;
        }
        if (entry->d_type == DT_DIR) {
            continue;
        }
        if (entry->d_type == DT_UNKNOWN) {
            const std::string full = std::string(SDCARD_MOUNT_POINT) + "/" + entry->d_name;
            struct stat st = {};
            if (stat(full.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) {
                continue;
            }
        }
        found.emplace_back(entry->d_name);
    }
    closedir(dir);

    std::sort(found.begin(), found.end(), [](const std::string &a, const std::string &b) {
        return strcasecmp(a.c_str(), b.c_str()) < 0;
    });

    const int cat_count = std::min(static_cast<int>(found.size()), IR_STORE_MAX_FILES);
    xSemaphoreTake(s_catalog_lock, portMAX_DELAY);
    if (s_catalog_files != nullptr) {
        for (int i = 0; i < cat_count; ++i) {
            std::snprintf(s_catalog_files[i], IR_STORE_NAME_MAX + 1, "%s", found[static_cast<size_t>(i)].c_str());
        }
    }
    s_catalog_count = cat_count;
    s_catalog_gen++;
    xSemaphoreGive(s_catalog_lock);

    const int out_cnt = (names != nullptr && max_files > 0) ? std::min(cat_count, max_files) : cat_count;
    if (names != nullptr && max_files > 0) {
        for (int i = 0; i < out_cnt; ++i) {
            std::snprintf(names[i], IR_STORE_NAME_MAX + 1, "%s", found[static_cast<size_t>(i)].c_str());
        }
    }
    return out_cnt;
}

int ir_store_get_cached_files(char names[][IR_STORE_NAME_MAX + 1], int max_files, uint32_t *out_gen)
{
    ensure_lock();
    xSemaphoreTake(s_catalog_lock, portMAX_DELAY);
    const int count = s_catalog_count;
    if (out_gen != nullptr) {
        *out_gen = s_catalog_gen;
    }
    int out_cnt = count;
    if (count > 0 && names != nullptr && max_files > 0 && s_catalog_files != nullptr) {
        out_cnt = std::min(count, max_files);
        std::memcpy(names, s_catalog_files, static_cast<size_t>(out_cnt) * sizeof(IrFileRow));
    }
    xSemaphoreGive(s_catalog_lock);
    return out_cnt;
}

uint32_t ir_store_get_catalog_gen(void)
{
    ensure_lock();
    xSemaphoreTake(s_catalog_lock, portMAX_DELAY);
    const uint32_t gen = s_catalog_gen;
    xSemaphoreGive(s_catalog_lock);
    return gen;
}

void ir_store_mark_sd_absent(void)
{
    ensure_lock();
    xSemaphoreTake(s_catalog_lock, portMAX_DELAY);
    s_catalog_count = -1;
    s_catalog_gen++;
    xSemaphoreGive(s_catalog_lock);
}

static void apply_cleared_ir(bool update_nvs, bool is_error, const char *err_msg)
{
    cab_ir_t *prev = nullptr;
    if (audio_task_swap_cab_ir(nullptr, &prev)) {
        cab_ir_free(prev);
        s_live_ir = nullptr;
    }

    if (update_nvs) {
        nvs_write_ir(nullptr);
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_info.loaded = false;
    s_info.loading = false;
    s_info.has_error = is_error;
    s_info.resampled = false;
    s_info.used_esp_ae_rate_cvt = false;
    s_info.in_sram = false;
    s_info.raw_frames = 0;
    s_info.resampled_frames = 0;
    s_info.active_taps = 0;
    s_info.wav_sample_rate_hz = 0.0;
    s_info.wav_channels = 0;
    s_info.norm_gain_db = 0.0f;
    s_info.load_ms = 0.0f;
    std::snprintf(s_info.name, sizeof(s_info.name), "none");
    s_info.pending_name[0] = '\0';
    if (is_error && err_msg != nullptr) {
        std::snprintf(s_info.error_msg, sizeof(s_info.error_msg), "%s", err_msg);
    } else {
        s_info.error_msg[0] = '\0';
    }
    xSemaphoreGive(s_lock);
}

static void perform_load_ir(const char *name, bool clear_nvs_on_missing)
{
    if (name == nullptr || name[0] == '\0' || strcasecmp(name, "none") == 0 || strcasecmp(name, "clear") == 0 ||
        strcasecmp(name, "off") == 0) {
        apply_cleared_ir(true, false, nullptr);
        ESP_LOGI(TAG, "cabinet IR cleared");
        return;
    }

    if (!valid_wav_filename(name)) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_info.loading = false;
        s_info.has_error = true;
        std::snprintf(s_info.error_msg, sizeof(s_info.error_msg), "Expected .wav filename");
        xSemaphoreGive(s_lock);
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_info.loading = true;
    s_info.has_error = false;
    s_info.error_msg[0] = '\0';
    std::snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", name);
    xSemaphoreGive(s_lock);

    if (sdcard_mount() != ESP_OK) {
        apply_cleared_ir(false, true, "SD card not mounted");
        return;
    }

    char path[256];
    std::snprintf(path, sizeof(path), "%s/%s", SDCARD_MOUNT_POINT, name);
    struct stat st = {};
    if (stat(path, &st) != 0 || !S_ISREG(st.st_mode)) {
        apply_cleared_ir(clear_nvs_on_missing, true, "WAV file not found on SD");
        ESP_LOGW(TAG, "IR absent on SD: %s", path);
        return;
    }

    /* Release previous IR's L2MEM before allocating the next one so 8ch NAM-P4 + IR never peak-overlap. */
    cab_ir_t *prev = nullptr;
    if (!audio_task_swap_cab_ir(nullptr, &prev)) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_info.loading = false;
        s_info.has_error = true;
        std::snprintf(s_info.error_msg, sizeof(s_info.error_msg), "Audio engine busy");
        xSemaphoreGive(s_lock);
        return;
    }
    cab_ir_free(prev);
    s_live_ir = nullptr;

    const int64_t t0 = esp_timer_get_time();
    cab_ir_t *next_ir = nullptr;
    cab_ir_meta_t meta = {};
    char err_buf[96] = "";
    const esp_err_t rc =
        cab_ir_load_wav(path, BOARD_AUDIO_SAMPLE_RATE_HZ, &next_ir, &meta, err_buf, sizeof(err_buf));
    if (rc != ESP_OK || next_ir == nullptr) {
        ESP_LOGE(TAG, "load %s failed: %s", name, err_buf[0] ? err_buf : esp_err_to_name(rc));
        apply_cleared_ir(true, true, err_buf[0] ? err_buf : "Failed to load WAV");
        return;
    }

    const int64_t t1 = esp_timer_get_time();
    const float load_ms = static_cast<float>((t1 - t0) / 1000.0);

    cab_ir_t * displaced = nullptr;
    if (!audio_task_swap_cab_ir(next_ir, &displaced)) {
        cab_ir_free(next_ir);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_info.loading = false;
        s_info.has_error = true;
        std::snprintf(s_info.error_msg, sizeof(s_info.error_msg), "Audio swap timeout");
        xSemaphoreGive(s_lock);
        return;
    }
    cab_ir_free(displaced);
    s_live_ir = next_ir;
    nvs_write_ir(name);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_info.loaded = true;
    s_info.loading = false;
    s_info.has_error = false;
    s_info.error_msg[0] = '\0';
    s_info.pending_name[0] = '\0';
    std::snprintf(s_info.name, sizeof(s_info.name), "%s", name);
    s_info.raw_frames = meta.raw_frames;
    s_info.resampled_frames = meta.resampled_frames;
    s_info.active_taps = meta.active_taps;
    s_info.wav_sample_rate_hz = meta.wav_sample_rate_hz;
    s_info.wav_channels = meta.wav_channels;
    s_info.resampled = meta.resampled;
    s_info.used_esp_ae_rate_cvt = meta.used_esp_ae_rate_cvt;
    s_info.in_sram = meta.in_sram;
    s_info.norm_gain_db = meta.norm_gain_db;
    s_info.load_ms = load_ms;
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG,
             "loaded %s: %lu taps (%s, src %.0f Hz %d ch%s, norm %+.2f dB, %.1f ms, free internal %u)",
             name, static_cast<unsigned long>(meta.active_taps), meta.in_sram ? "L2MEM" : "PSRAM",
             meta.wav_sample_rate_hz, meta.wav_channels,
             meta.resampled ? (meta.used_esp_ae_rate_cvt ? " -> 48k esp_ae_rate_cvt" : " -> 48k cubic") : "",
             meta.norm_gain_db, load_ms,
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
}

static void perform_step_ir(int delta)
{
    TempIrFiles files(alloc_ir_file_table());
    if (!files) {
        return;
    }
    int count = ir_store_get_cached_files(files.get(), IR_STORE_MAX_FILES, nullptr);
    if (count < 0) {
        count = ir_store_scan_files(files.get(), IR_STORE_MAX_FILES);
    }
    if (count <= 0) {
        apply_cleared_ir(false, count < 0, count < 0 ? "SD card not mounted" : "No .wav files on /sdcard");
        return;
    }

    char cur_name[IR_STORE_NAME_MAX + 1] = "";
    bool was_loaded = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    was_loaded = s_info.loaded;
    std::snprintf(cur_name, sizeof(cur_name), "%s", s_info.name);
    xSemaphoreGive(s_lock);

    int cur_idx = -1;
    if (was_loaded) {
        for (int i = 0; i < count; ++i) {
            if (strcasecmp(files[i], cur_name) == 0) {
                cur_idx = i;
                break;
            }
        }
    }

    int next_idx = 0;
    if (cur_idx < 0) {
        next_idx = (delta >= 0) ? 0 : (count - 1);
    } else {
        next_idx = (cur_idx + delta) % count;
        if (next_idx < 0) {
            next_idx += count;
        }
    }

    perform_load_ir(files[next_idx], false);
}

static void ir_worker(void *arg)
{
    (void)arg;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        while (true) {
            IrReqKind kind = IrReqKind::None;
            char req_name[IR_STORE_NAME_MAX + 1] = "";
            int req_delta = 0;
            uint32_t seq = 0;

            xSemaphoreTake(s_lock, portMAX_DELAY);
            kind = s_req_kind;
            seq = s_req_seq;
            std::snprintf(req_name, sizeof(req_name), "%s", s_req_name);
            req_delta = s_req_delta;
            s_req_kind = IrReqKind::None;
            xSemaphoreGive(s_lock);

            if (kind == IrReqKind::None) {
                break;
            }

            if (kind == IrReqKind::RestoreNvs) {
                char saved[IR_STORE_NAME_MAX + 1] = "";
                if (nvs_read_ir(saved, sizeof(saved))) {
                    ESP_LOGI(TAG, "restoring NVS cabinet IR: %s", saved);
                    perform_load_ir(saved, false);
                }
            } else if (kind == IrReqKind::LoadByName) {
                perform_load_ir(req_name, true);
            } else if (kind == IrReqKind::StepDelta) {
                perform_step_ir(req_delta);
            }

            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (seq > s_done_seq) {
                s_done_seq = seq;
            }
            xSemaphoreGive(s_lock);
        }
    }
}

void ir_store_init(void)
{
    ensure_lock();

    float max_err = 0.0f;
    const bool ok = cab_ir_self_test(&max_err);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_info.self_test_ok = ok;
    s_info.self_test_max_err = max_err;
    xSemaphoreGive(s_lock);

    if (ok) {
        ESP_LOGI(TAG, "cab_ir %d-tap FIR self-test PASS (max_abs_err %.7f)", CAB_IR_MAX_TAPS, max_err);
    } else {
        ESP_LOGE(TAG, "cab_ir %d-tap FIR self-test FAIL (max_abs_err %.7f)", CAB_IR_MAX_TAPS, max_err);
    }

    if (s_worker_task == nullptr) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_req_kind = IrReqKind::RestoreNvs;
        s_req_seq = 1;
        xSemaphoreGive(s_lock);

        const uint32_t stack_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
        if (xTaskCreatePinnedToCoreWithCaps(ir_worker, "ir_worker", 16384, nullptr, 3, &s_worker_task, 0,
                                            stack_caps) != pdPASS) {
            xTaskCreatePinnedToCore(ir_worker, "ir_worker", 12288, nullptr, 3, &s_worker_task, 0);
        }
        if (s_worker_task != nullptr) {
            xTaskNotifyGive(s_worker_task);
        }
    }
}

void ir_store_get_info(ir_store_info_t *out)
{
    if (out == nullptr) {
        return;
    }
    ensure_lock();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_info;
    xSemaphoreGive(s_lock);
}

const char *ir_store_name(void)
{
    ensure_lock();
    return s_info.name;
}

esp_err_t ir_store_request_load(const char *name)
{
    ensure_lock();
    if (s_worker_task == nullptr || name == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    std::snprintf(s_req_name, sizeof(s_req_name), "%s", name);
    s_req_kind = IrReqKind::LoadByName;
    s_req_seq++;
    if (name[0] != '\0' && strcasecmp(name, "none") != 0 && strcasecmp(name, "clear") != 0 &&
        strcasecmp(name, "off") != 0) {
        s_info.loading = true;
        std::snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", name);
    }
    xSemaphoreGive(s_lock);

    xTaskNotifyGive(s_worker_task);
    return ESP_OK;
}

esp_err_t ir_store_request_step(int delta)
{
    ensure_lock();
    if (s_worker_task == nullptr || delta == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_req_delta = (delta > 0) ? 1 : -1;
    s_req_kind = IrReqKind::StepDelta;
    s_req_seq++;
    xSemaphoreGive(s_lock);

    xTaskNotifyGive(s_worker_task);
    return ESP_OK;
}

static void wait_ir_worker_seq(uint32_t wait_seq, uint32_t timeout_ms)
{
    const TickType_t t_start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - t_start) < pdMS_TO_TICKS(timeout_ms)) {
        uint32_t done = 0;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        done = s_done_seq;
        xSemaphoreGive(s_lock);
        if (done >= wait_seq) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

int ir_store_list(void)
{
    TempIrFiles files(alloc_ir_file_table());
    if (!files) {
        return 1;
    }
    const int count = ir_store_scan_files(files.get(), IR_STORE_MAX_FILES);
    if (count < 0) {
        std::printf("sd card absent\n");
        return 1;
    }
    if (count == 0) {
        std::printf("no .wav files\n");
        return 0;
    }

    ir_store_info_t cur = {};
    ir_store_get_info(&cur);
    for (int i = 0; i < count; ++i) {
        const std::string full = std::string(SDCARD_MOUNT_POINT) + "/" + files[i];
        struct stat st = {};
        const unsigned long kb =
            (stat(full.c_str(), &st) == 0) ? static_cast<unsigned long>((st.st_size + 512) / 1024) : 0ul;
        const char mark = (cur.loaded && strcasecmp(cur.name, files[i]) == 0) ? '*' : ' ';
        std::printf("%c [%d] %s (%lu KB)\n", mark, i + 1, files[i], kb);
    }
    return 0;
}

static void print_ir_summary(const ir_store_info_t &info)
{
    audio_task_stats st = {};
    audio_task_copy_stats(&st);

    if (info.loading) {
        std::printf("ir loading: %s\n", info.pending_name);
        return;
    }
    if (!info.loaded) {
        if (info.has_error) {
            std::printf("ir none (last error: %s)\n", info.error_msg);
        } else {
            std::printf("ir none\n");
        }
        return;
    }
    std::printf("ir %s (%s)\n", info.name, st.ir_enabled ? "enabled" : "muted");
    std::printf("  taps %lu / %d (%.2f ms @ 48 kHz) | mem %s\n", static_cast<unsigned long>(info.active_taps),
                CAB_IR_MAX_TAPS, (static_cast<double>(info.active_taps) * 1000.0) / BOARD_AUDIO_SAMPLE_RATE_HZ,
                info.in_sram ? "L2MEM" : "PSRAM");
    std::printf("  wav %.0f Hz %d ch (%lu frames)%s | passband_norm %+.2f dB | load_ms %.1f\n",
                info.wav_sample_rate_hz, info.wav_channels, static_cast<unsigned long>(info.raw_frames),
                info.resampled ? (info.used_esp_ae_rate_cvt ? " -> 48000 Hz (esp_ae_rate_cvt)" : " -> 48000 Hz (cubic)")
                               : "",
                info.norm_gain_db, info.load_ms);
}

int ir_store_load(const char *name)
{
    ensure_lock();
    if (name == nullptr || name[0] == '\0') {
        ir_store_info_t info = {};
        ir_store_get_info(&info);
        print_ir_summary(info);
        return 0;
    }

    char resolved[IR_STORE_NAME_MAX + 1] = "";
    bool all_digits = true;
    for (const char *p = name; *p != '\0'; ++p) {
        if (!std::isdigit(static_cast<unsigned char>(*p))) {
            all_digits = false;
            break;
        }
    }

    if (all_digits) {
        const long idx = std::strtol(name, nullptr, 10);
        TempIrFiles files(alloc_ir_file_table());
        if (!files) {
            return 1;
        }
        const int count = ir_store_scan_files(files.get(), IR_STORE_MAX_FILES);
        if (count < 0) {
            std::printf("sd card absent\n");
            return 1;
        }
        if (idx < 1 || idx > count) {
            std::printf("ir index out of range (1..%d)\n", count);
            return 1;
        }
        std::snprintf(resolved, sizeof(resolved), "%s", files[idx - 1]);
    } else {
        std::snprintf(resolved, sizeof(resolved), "%s", name);
    }

    uint32_t wait_seq = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    std::snprintf(s_req_name, sizeof(s_req_name), "%s", resolved);
    s_req_kind = IrReqKind::LoadByName;
    s_req_seq++;
    wait_seq = s_req_seq;
    xSemaphoreGive(s_lock);

    xTaskNotifyGive(s_worker_task);
    wait_ir_worker_seq(wait_seq, 15000);

    ir_store_info_t info = {};
    ir_store_get_info(&info);
    print_ir_summary(info);
    return info.has_error ? 1 : 0;
}
