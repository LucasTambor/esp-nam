#include "model_store.h"

#include "audio_task.h"
#include "board_audio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nam_amp.h"
#include "nam_riscv.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdcard.h"
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <memory>
#include <string>
#include <strings.h>
#include <sys/stat.h>

static const char *TAG = "model_store";
static constexpr const char *kNvsNamespace = "nam";
static constexpr const char *kNvsKey = "model";

enum class ReqKind : uint8_t {
    None = 0,
    RestoreNvs,
    LoadByName,
    StepDelta,
    SetSlim,
    SuspendRemote,
    ResumeRemote,
};

using ModelFileRow = char[MODEL_STORE_NAME_MAX + 1];

static ModelFileRow *alloc_model_file_table(void)
{
    void *p = heap_caps_calloc(MODEL_STORE_MAX_FILES, sizeof(ModelFileRow), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p == nullptr) {
        p = heap_caps_calloc(MODEL_STORE_MAX_FILES, sizeof(ModelFileRow), MALLOC_CAP_8BIT);
    }
    return static_cast<ModelFileRow *>(p);
}

struct HeapCapsDeleter {
    void operator()(ModelFileRow *p) const
    {
        if (p != nullptr) {
            heap_caps_free(p);
        }
    }
};

struct NamRiscvDeleter {
    void operator()(nam_riscv_model_t *m) const
    {
        if (m != nullptr) {
            nam_riscv_free(m);
        }
    }
};

using TempModelFiles = std::unique_ptr<ModelFileRow[], HeapCapsDeleter>;
using UniqueNamModel = std::unique_ptr<nam_riscv_model_t, NamRiscvDeleter>;

static SemaphoreHandle_t s_state_lock = nullptr;
static SemaphoreHandle_t s_catalog_lock = nullptr;
static TaskHandle_t s_worker_task = nullptr;
static UniqueNamModel s_live;
static model_store_info_t s_info = {};
static ModelFileRow *s_catalog_files = nullptr;
static int s_catalog_count = -2;
static uint32_t s_catalog_gen = 0;

static ReqKind s_req_kind = ReqKind::None;
static char s_req_name[MODEL_STORE_NAME_MAX + 1] = "";
static int s_req_delta = 0;
static int s_req_restore_bypass = 0;
static float s_slim_target = 1.0f;
static uint32_t s_req_seq = 0;
static uint32_t s_done_seq = 0;
static bool s_worker_busy = false;
static char s_suspended_name[MODEL_STORE_NAME_MAX + 1] = "none";

static constexpr int kPrecalQueueCap = 8;
static char s_precal_queue[kPrecalQueueCap][MODEL_STORE_NAME_MAX + 1] = {};
static int s_precal_count = 0;
static bool s_precal_abort = false;
static model_store_precal_done_fn s_precal_cb = nullptr;
static void *s_precal_cb_ctx = nullptr;

static float clamp01(float v)
{
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

static void ensure_locks(void)
{
    if (s_catalog_lock == nullptr) {
        s_catalog_lock = xSemaphoreCreateMutex();
    }
    if (s_catalog_files == nullptr) {
        s_catalog_files = alloc_model_file_table();
    }
    if (s_state_lock == nullptr) {
        s_state_lock = xSemaphoreCreateMutex();
        snprintf(s_info.name, sizeof(s_info.name), "none");
        snprintf(s_info.architecture, sizeof(s_info.architecture), "none");
        snprintf(s_info.engine, sizeof(s_info.engine), "Idle");
        s_info.slim_value = s_slim_target;
        s_info.heap_internal_free = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        s_info.heap_spiram_free = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    }
}

static void worker_yield(void)
{
    vTaskDelay(1);
}

static void on_loading_progress(int pct, const char *stage)
{
    if (s_state_lock == nullptr) {
        return;
    }
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.loading_pct = pct;
    if (stage != nullptr) {
        snprintf(s_info.loading_stage, sizeof(s_info.loading_stage), "%s (%d%%)", stage, pct);
    }
    xSemaphoreGive(s_state_lock);
}

static void set_loading_stage(int pct, const char *stage)
{
    if (s_state_lock == nullptr) {
        return;
    }
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.loading_pct = pct;
    snprintf(s_info.loading_stage, sizeof(s_info.loading_stage), "%s", stage != nullptr ? stage : "");
    xSemaphoreGive(s_state_lock);
}

static void log_heap(const char *step)
{
    ESP_LOGI(TAG, "%s heap internal %u spiram %u", step,
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
}

static bool valid_model_filename(const char *name)
{
    if (name == nullptr || name[0] == '\0' || name[0] == '.') {
        return false;
    }
    const size_t len = strlen(name);
    if (len < 5 || len > MODEL_STORE_NAME_MAX) {
        return false;
    }
    if (strchr(name, '/') != nullptr || strchr(name, '\\') != nullptr) {
        return false;
    }
    const char *dot = strrchr(name, '.');
    if (dot == nullptr) {
        return false;
    }
    return strcasecmp(dot, ".nam") == 0 || strcasecmp(dot, ".namb") == 0;
}

static bool nvs_read_model(char *out)
{
    nvs_handle_t handle;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    size_t length = MODEL_STORE_NAME_MAX + 1;
    const esp_err_t err = nvs_get_str(handle, kNvsKey, out, &length);
    nvs_close(handle);
    return err == ESP_OK;
}

static void nvs_write_model(const char *name)
{
    nvs_handle_t handle;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) {
        ESP_LOGW(TAG, "nvs open failed");
        return;
    }
    if (nvs_set_str(handle, kNvsKey, name) != ESP_OK) {
        ESP_LOGW(TAG, "nvs write failed");
    } else {
        nvs_commit(handle);
    }
    nvs_close(handle);
}

static void nvs_erase_model(void)
{
    nvs_handle_t handle;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) {
        return;
    }
    nvs_erase_key(handle, kNvsKey);
    nvs_commit(handle);
    nvs_close(handle);
}

static bool read_p4cache_file(const std::string &cache_path, nam_riscv_cal_blob_t *out)
{
    FILE *fp = fopen(cache_path.c_str(), "rb");
    if (fp == nullptr) {
        return false;
    }
    const size_t n = fread(out, 1, sizeof(*out), fp);
    fclose(fp);
    return n == sizeof(*out) && out->magic == NAM_RISCV_CACHE_MAGIC && out->version == NAM_RISCV_CACHE_VERSION;
}

static void write_p4cache_file(const std::string &cache_path, const nam_riscv_cal_blob_t &blob)
{
    FILE *fp = fopen(cache_path.c_str(), "wb");
    if (fp == nullptr) {
        ESP_LOGW(TAG, "could not write %s", cache_path.c_str());
        return;
    }
    const size_t n = fwrite(&blob, 1, sizeof(blob), fp);
    fclose(fp);
    if (n == sizeof(blob)) {
        ESP_LOGI(TAG, "saved calibration cache %s (%u bytes)", cache_path.c_str(), static_cast<unsigned>(sizeof(blob)));
    }
}

static void apply_cleared_state(bool erase_nvs, bool force_bypass, const char *err_msg)
{
    if (audio_task_hold_nam()) {
        audio_task_release_nam(nullptr, 0.0f);
    }
    s_live.reset();
    if (erase_nvs) {
        nvs_erase_model();
    }
    if (force_bypass) {
        audio_task_set_bypass(1);
    }

    const uint32_t free_int = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    const uint32_t free_psram = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.loaded = false;
    s_info.loading = false;
    s_info.has_loudness = false;
    s_info.is_slimmable = false;
    s_info.is_p4_pie = false;
    s_info.from_p4cache = false;
    s_info.loading_pct = 0;
    s_info.loading_stage[0] = '\0';
    snprintf(s_info.name, sizeof(s_info.name), "none");
    s_info.pending_name[0] = '\0';
    snprintf(s_info.architecture, sizeof(s_info.architecture), "none");
    snprintf(s_info.engine, sizeof(s_info.engine), "Idle");
    s_info.channels = 0;
    s_info.submodel_count = 0;
    s_info.weight_count = 0;
    s_info.sample_rate_hz = 0.0;
    s_info.loudness_db = 0.0f;
    s_info.output_gain_db = 0.0f;
    s_info.slim_value = s_slim_target;
    s_info.rms_error = 0.0f;
    s_info.load_ms = 0.0f;
    s_info.heap_internal_free = free_int;
    s_info.heap_spiram_free = free_psram;
    if (err_msg != nullptr && err_msg[0] != '\0') {
        s_info.has_error = true;
        snprintf(s_info.error_msg, sizeof(s_info.error_msg), "%s", err_msg);
    } else {
        s_info.has_error = false;
        s_info.error_msg[0] = '\0';
    }
    xSemaphoreGive(s_state_lock);
}

static void perform_load(const char *name, bool clear_nvs_on_missing)
{
    if (strcmp(name, "none") == 0) {
        apply_cleared_state(true, true, nullptr);
        ESP_LOGI(TAG, "model cleared; bypass on; heap internal %u spiram %u",
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
        return;
    }

    if (!valid_model_filename(name)) {
        apply_cleared_state(clear_nvs_on_missing, true, "Invalid .nam/.namb filename");
        ESP_LOGW(TAG, "rejected invalid model name: %s", name);
        return;
    }

    float slim_val = 1.0f;
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.loading = true;
    s_info.loading_pct = 5;
    snprintf(s_info.loading_stage, sizeof(s_info.loading_stage), "Reading %s...", name);
    s_info.has_error = false;
    s_info.error_msg[0] = '\0';
    snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", name);
    slim_val = s_slim_target;
    xSemaphoreGive(s_state_lock);

    if (sdcard_mount() != ESP_OK) {
        apply_cleared_state(false, true, "SD card absent");
        ESP_LOGW(TAG, "cannot load %s: SD card absent", name);
        return;
    }

    const std::string path_str = std::string(SDCARD_MOUNT_POINT) + "/" + name;
    const char *path = path_str.c_str();
    struct stat st = {};
    if (stat(path, &st) != 0 || S_ISDIR(st.st_mode)) {
        apply_cleared_state(clear_nvs_on_missing, true, "File not found on SD");
        ESP_LOGW(TAG, "model absent on SD: %s", path);
        return;
    }

    if (!audio_task_hold_nam()) {
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        s_info.loading = false;
        s_info.has_error = true;
        snprintf(s_info.error_msg, sizeof(s_info.error_msg), "Audio engine busy");
        xSemaphoreGive(s_state_lock);
        return;
    }
    audio_task_release_nam(nullptr, 0.0f);
    s_live.reset();
    log_heap("before load");

    const int64_t t0 = esp_timer_get_time();

    /* Probe both 8ch (.p4cache) and 3ch (.lite.p4cache) 616-byte cache blobs so the .nam file is read once. */
    const std::string full_cache_path = path_str + ".p4cache";
    const std::string lite_cache_path = path_str + ".lite.p4cache";
    nam_riscv_cal_blob_t cached_full{};
    nam_riscv_cal_blob_t cached_lite{};
    const bool had_full = read_p4cache_file(full_cache_path, &cached_full);
    const bool had_lite = read_p4cache_file(lite_cache_path, &cached_lite);

    const nam_riscv_cal_blob_t *candidate_cache = nullptr;
    if (slim_val < 0.5f && had_lite) {
        candidate_cache = &cached_lite;
    } else if (had_full) {
        candidate_cache = &cached_full;
    } else if (had_lite) {
        candidate_cache = &cached_lite;
    }
    if (candidate_cache != nullptr) {
        set_loading_stage(70, "Restoring PIE cache");
    }

    nam_riscv_meta_t meta{};
    nam_riscv_cal_blob_t produced{};
    nam_riscv_model_t *raw_model = nullptr;
    char err_buf[96] = "";

    const esp_err_t load_rc = nam_riscv_load_file(path, slim_val, candidate_cache, &produced, worker_yield,
                                                  on_loading_progress, &raw_model, &meta, err_buf, sizeof(err_buf));
    if (load_rc != ESP_OK || raw_model == nullptr) {
        const char *reason = (err_buf[0] != '\0') ? err_buf : "Model load failed";
        ESP_LOGE(TAG, "load %s failed: %s", name, reason);
        apply_cleared_state(true, true, reason);
        return;
    }

    UniqueNamModel next(raw_model);
    const bool cache_matched = (candidate_cache != nullptr) &&
                               (candidate_cache->channels == produced.channels) &&
                               (candidate_cache->weights_crc32 == produced.weights_crc32);
    if (!cache_matched) {
        const std::string &target_cache =
            (meta.channels == NAM_RISCV_CHANNELS_LITE) ? lite_cache_path : full_cache_path;
        write_p4cache_file(target_cache, produced);
    }

    set_loading_stage(95, "Finalizing audio buffers");
    nam_amp_prepare(next.get(), static_cast<double>(BOARD_AUDIO_SAMPLE_RATE_HZ), BOARD_AUDIO_BLOCK_FRAMES);

    const int64_t t1 = esp_timer_get_time();
    const float load_ms = static_cast<float>((t1 - t0) / 1000.0);
    const bool has_loud = nam_riscv_has_loudness(next.get());
    const float loud_db = has_loud ? static_cast<float>(nam_riscv_get_loudness(next.get())) : 0.0f;
    const float norm_gain_db = nam_amp_output_gain_db(next.get());
    const double sr_hz = nam_riscv_get_expected_sample_rate(next.get());

    if (!audio_task_hold_nam()) {
        ESP_LOGW(TAG, "audio hold timed out publishing %s", name);
        return;
    }
    s_live = std::move(next);
    audio_task_release_nam(s_live.get(), norm_gain_db);
    audio_task_set_bypass(0);
    nvs_write_model(name);

    const uint32_t free_int = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    const uint32_t free_psram = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.loaded = true;
    s_info.loading = false;
    s_info.loading_pct = 100;
    s_info.loading_stage[0] = '\0';
    s_info.has_error = false;
    s_info.error_msg[0] = '\0';
    s_info.has_loudness = has_loud;
    s_info.is_slimmable = meta.is_slimmable;
    s_info.is_p4_pie = true;
    s_info.from_p4cache = cache_matched;
    snprintf(s_info.name, sizeof(s_info.name), "%s", name);
    s_info.pending_name[0] = '\0';
    snprintf(s_info.architecture, sizeof(s_info.architecture), "%s", meta.architecture);
    snprintf(s_info.engine, sizeof(s_info.engine), "NAM-RISCV PIE %dch", meta.channels);
    s_info.channels = meta.channels;
    s_info.submodel_count = meta.submodel_count;
    s_info.weight_count = meta.weight_count;
    s_info.sample_rate_hz = sr_hz;
    s_info.loudness_db = loud_db;
    s_info.output_gain_db = norm_gain_db;
    s_info.slim_value = slim_val;
    s_info.rms_error = produced.rms_error;
    s_info.load_ms = load_ms;
    s_info.heap_internal_free = free_int;
    s_info.heap_spiram_free = free_psram;
    xSemaphoreGive(s_state_lock);

    const char *cache_tag =
        cache_matched ? (meta.channels == NAM_RISCV_CHANNELS_LITE ? ".lite.p4cache" : ".p4cache") : "calibrated";
    ESP_LOGI(TAG,
             "live \"%s\" | engine NAM-RISCV PIE %dch (%s) | rms_error %.6f | weights %u | loudness %.2f dB | "
             "norm_gain %.2f dB | %.1f ms | heap internal %u spiram %u",
             name, meta.channels, cache_tag, produced.rms_error, static_cast<unsigned>(meta.weight_count), loud_db,
             norm_gain_db, load_ms, static_cast<unsigned>(free_int), static_cast<unsigned>(free_psram));
}

static void perform_set_slim(float slim_val)
{
    char cur_name[MODEL_STORE_NAME_MAX + 1] = "";
    bool reload_needed = false;

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_slim_target = slim_val;
    s_info.slim_value = slim_val;
    if (s_info.loaded && s_info.is_slimmable) {
        snprintf(cur_name, sizeof(cur_name), "%s", s_info.name);
        reload_needed = true;
    }
    xSemaphoreGive(s_state_lock);

    if (reload_needed) {
        perform_load(cur_name, false);
    }
}

int model_store_scan_files(char names[][MODEL_STORE_NAME_MAX + 1], int max_files)
{
    ensure_locks();
    if (sdcard_mount() != ESP_OK) {
        model_store_mark_sd_absent();
        return -1;
    }
    DIR *dir = opendir(SDCARD_MOUNT_POINT);
    if (dir == nullptr) {
        model_store_mark_sd_absent();
        return -1;
    }

    TempModelFiles scanned(alloc_model_file_table());
    if (!scanned) {
        closedir(dir);
        return -1;
    }
    int count = 0;
    while (struct dirent *entry = readdir(dir)) {
        if (!valid_model_filename(entry->d_name)) {
            continue;
        }
        if (entry->d_type == DT_DIR) {
            continue;
        }
        if (entry->d_type == DT_UNKNOWN) {
            const std::string full = std::string(SDCARD_MOUNT_POINT) + "/" + entry->d_name;
            struct stat st = {};
            if (stat(full.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) {
                continue;
            }
        }
        if (count < MODEL_STORE_MAX_FILES) {
            const size_t nlen = strlen(entry->d_name);
            memcpy(scanned[count], entry->d_name, nlen + 1);
            count++;
        }
    }
    closedir(dir);

    for (int i = 1; i < count; ++i) {
        char key[MODEL_STORE_NAME_MAX + 1];
        memcpy(key, scanned[i], sizeof(key));
        int j = i - 1;
        while (j >= 0 && strcasecmp(scanned[j], key) > 0) {
            memcpy(scanned[j + 1], scanned[j], sizeof(key));
            --j;
        }
        memcpy(scanned[j + 1], key, sizeof(key));
    }

    xSemaphoreTake(s_catalog_lock, portMAX_DELAY);
    if (count > 0 && s_catalog_files != nullptr) {
        memcpy(s_catalog_files, scanned.get(), static_cast<size_t>(count) * sizeof(ModelFileRow));
    }
    s_catalog_count = count;
    s_catalog_gen++;
    xSemaphoreGive(s_catalog_lock);

    const int out_cnt = (names != nullptr && max_files > 0) ? std::min(count, max_files) : count;
    if (names != nullptr && max_files > 0 && out_cnt > 0) {
        memcpy(names, scanned.get(), static_cast<size_t>(out_cnt) * sizeof(ModelFileRow));
    }
    return out_cnt;
}

int model_store_get_cached_files(char names[][MODEL_STORE_NAME_MAX + 1], int max_files, uint32_t *out_gen)
{
    ensure_locks();
    xSemaphoreTake(s_catalog_lock, portMAX_DELAY);
    const int count = s_catalog_count;
    if (out_gen != nullptr) {
        *out_gen = s_catalog_gen;
    }
    int out_cnt = count;
    if (count > 0 && names != nullptr && max_files > 0 && s_catalog_files != nullptr) {
        out_cnt = std::min(count, max_files);
        memcpy(names, s_catalog_files, static_cast<size_t>(out_cnt) * sizeof(ModelFileRow));
    }
    xSemaphoreGive(s_catalog_lock);
    return out_cnt;
}

uint32_t model_store_get_catalog_gen(void)
{
    ensure_locks();
    xSemaphoreTake(s_catalog_lock, portMAX_DELAY);
    const uint32_t gen = s_catalog_gen;
    xSemaphoreGive(s_catalog_lock);
    return gen;
}

void model_store_mark_sd_absent(void)
{
    ensure_locks();
    xSemaphoreTake(s_catalog_lock, portMAX_DELAY);
    s_catalog_count = -1;
    s_catalog_gen++;
    xSemaphoreGive(s_catalog_lock);
}

static void perform_step(int delta)
{
    TempModelFiles files(alloc_model_file_table());
    if (!files) {
        return;
    }
    int count = model_store_get_cached_files(files.get(), MODEL_STORE_MAX_FILES, nullptr);
    if (count < 0) {
        count = model_store_scan_files(files.get(), MODEL_STORE_MAX_FILES);
    }
    if (count < 0) {
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        s_info.loading = false;
        s_info.has_error = true;
        snprintf(s_info.error_msg, sizeof(s_info.error_msg), "SD card absent");
        xSemaphoreGive(s_state_lock);
        return;
    }
    if (count == 0) {
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        s_info.loading = false;
        s_info.has_error = true;
        snprintf(s_info.error_msg, sizeof(s_info.error_msg), "No .nam files on SD");
        xSemaphoreGive(s_state_lock);
        return;
    }

    char current[MODEL_STORE_NAME_MAX + 1];
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    snprintf(current, sizeof(current), "%s", s_info.name);
    xSemaphoreGive(s_state_lock);

    int cur_idx = -1;
    for (int i = 0; i < count; ++i) {
        if (strcasecmp(files[i], current) == 0) {
            cur_idx = i;
            break;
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
    perform_load(files[next_idx], false);
}

static void perform_suspend_remote(void)
{
    char cur[MODEL_STORE_NAME_MAX + 1] = "none";
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    if (s_info.loaded && valid_model_filename(s_info.name)) {
        snprintf(cur, sizeof(cur), "%s", s_info.name);
    }
    xSemaphoreGive(s_state_lock);

    if (strcmp(cur, "none") == 0) {
        char nvs_cur[MODEL_STORE_NAME_MAX + 1] = "";
        if (nvs_read_model(nvs_cur) && valid_model_filename(nvs_cur)) {
            snprintf(cur, sizeof(cur), "%s", nvs_cur);
        }
    }

    apply_cleared_state(false, true, nullptr);

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    snprintf(s_suspended_name, sizeof(s_suspended_name), "%s", cur);
    xSemaphoreGive(s_state_lock);

    ESP_LOGI(TAG, "suspended \"%s\" for remote load; heap internal %u spiram %u", cur,
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
}

static void perform_precalibrate(const char *name)
{
    if (!valid_model_filename(name)) {
        return;
    }

    float slim_val = 1.0f;
    model_store_precal_done_fn cb = nullptr;
    void *cb_ctx = nullptr;

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    slim_val = s_slim_target;
    cb = s_precal_cb;
    cb_ctx = s_precal_cb_ctx;
    s_info.loading = true;
    s_info.loading_pct = 5;
    snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", name);
    snprintf(s_info.loading_stage, sizeof(s_info.loading_stage), "Pre-calibrating %s...", name);
    xSemaphoreGive(s_state_lock);

    const std::string path_str = std::string(SDCARD_MOUNT_POINT) + "/" + name;
    const std::string full_cache_path = path_str + ".p4cache";
    const std::string lite_cache_path = path_str + ".lite.p4cache";

    nam_riscv_cal_blob_t cached_full{};
    nam_riscv_cal_blob_t cached_lite{};
    const bool had_full = read_p4cache_file(full_cache_path, &cached_full);
    const bool had_lite = read_p4cache_file(lite_cache_path, &cached_lite);
    const nam_riscv_cal_blob_t *candidate_cache =
        (slim_val < 0.5f) ? (had_lite ? &cached_lite : nullptr) : (had_full ? &cached_full : nullptr);

    nam_riscv_meta_t meta{};
    nam_riscv_cal_blob_t produced{};
    nam_riscv_model_t *raw_model = nullptr;
    char err_buf[96] = "";
    const esp_err_t rc = nam_riscv_load_file(path_str.c_str(), slim_val, candidate_cache, &produced, worker_yield,
                                             on_loading_progress, &raw_model, &meta, err_buf, sizeof(err_buf));
    if (raw_model != nullptr) {
        nam_riscv_free(raw_model);
        raw_model = nullptr;
    }

    bool ok = (rc == ESP_OK);
    if (ok) {
        const bool cache_matched = (candidate_cache != nullptr) &&
                                   (candidate_cache->channels == produced.channels) &&
                                   (candidate_cache->weights_crc32 == produced.weights_crc32);
        if (!cache_matched) {
            const std::string &target_cache =
                (meta.channels == NAM_RISCV_CHANNELS_LITE) ? lite_cache_path : full_cache_path;
            write_p4cache_file(target_cache, produced);
        }

        /* For SlimmableContainer captures, also pre-build the companion 3ch/8ch cache if absent and not aborted. */
        bool abort_now = false;
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        abort_now = s_precal_abort || (s_req_kind != ReqKind::None);
        xSemaphoreGive(s_state_lock);

        const float alt_slim = (slim_val < 0.5f) ? 1.0f : 0.0f;
        const bool have_alt = (slim_val < 0.5f) ? had_full : had_lite;
        if (meta.is_slimmable && !have_alt && !abort_now) {
            nam_riscv_meta_t alt_meta{};
            nam_riscv_cal_blob_t alt_prod{};
            nam_riscv_model_t *alt_model = nullptr;
            char alt_err[96] = "";
            if (nam_riscv_load_file(path_str.c_str(), alt_slim, nullptr, &alt_prod, worker_yield, on_loading_progress,
                                    &alt_model, &alt_meta, alt_err, sizeof(alt_err)) == ESP_OK) {
                if (alt_model != nullptr) {
                    nam_riscv_free(alt_model);
                }
                const std::string &alt_cache =
                    (alt_meta.channels == NAM_RISCV_CHANNELS_LITE) ? lite_cache_path : full_cache_path;
                write_p4cache_file(alt_cache, alt_prod);
            } else if (alt_model != nullptr) {
                nam_riscv_free(alt_model);
            }
        }
    }

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.loading = false;
    s_info.loading_pct = 0;
    s_info.pending_name[0] = '\0';
    s_info.loading_stage[0] = '\0';
    s_info.heap_internal_free = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    s_info.heap_spiram_free = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    xSemaphoreGive(s_state_lock);

    if (cb != nullptr) {
        cb(cb_ctx, name, ok, meta.channels, produced.rms_error, err_buf);
    }
}

static void model_worker_task(void *arg)
{
    (void)arg;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        while (true) {
            ReqKind kind = ReqKind::None;
            char target[MODEL_STORE_NAME_MAX + 1] = "";
            char precal_target[MODEL_STORE_NAME_MAX + 1] = "";
            int delta = 0;
            int restore_bypass = 0;
            float slim_val = 1.0f;
            uint32_t seq = 0;

            xSemaphoreTake(s_state_lock, portMAX_DELAY);
            kind = s_req_kind;
            if (kind != ReqKind::None) {
                snprintf(target, sizeof(target), "%s", s_req_name);
                delta = s_req_delta;
                restore_bypass = s_req_restore_bypass;
                slim_val = s_slim_target;
                seq = s_req_seq;
                s_req_kind = ReqKind::None;
                s_worker_busy = true;
            } else if (s_precal_count > 0) {
                snprintf(precal_target, sizeof(precal_target), "%s", s_precal_queue[0]);
                for (int i = 1; i < s_precal_count; ++i) {
                    memcpy(s_precal_queue[i - 1], s_precal_queue[i], sizeof(s_precal_queue[0]));
                }
                s_precal_count--;
                s_worker_busy = true;
            } else {
                s_worker_busy = false;
            }
            xSemaphoreGive(s_state_lock);

            if (kind == ReqKind::None && precal_target[0] == '\0') {
                break;
            }

            if (kind == ReqKind::RestoreNvs) {
                char stored[MODEL_STORE_NAME_MAX + 1] = "";
                if (nvs_read_model(stored)) {
                    if (valid_model_filename(stored)) {
                        ESP_LOGI(TAG, "restoring NVS model: %s", stored);
                        perform_load(stored, false);
                    } else {
                        ESP_LOGW(TAG, "clearing invalid NVS model entry: %s", stored);
                        nvs_erase_model();
                    }
                }
            } else if (kind == ReqKind::LoadByName) {
                perform_load(target, false);
            } else if (kind == ReqKind::StepDelta) {
                perform_step(delta);
            } else if (kind == ReqKind::SetSlim) {
                perform_set_slim(slim_val);
            } else if (kind == ReqKind::SuspendRemote) {
                perform_suspend_remote();
            } else if (kind == ReqKind::ResumeRemote) {
                perform_load(target, false);
                if (strcmp(target, "none") != 0 && restore_bypass != 0) {
                    audio_task_set_bypass(1);
                }
            } else if (precal_target[0] != '\0') {
                perform_precalibrate(precal_target);
            }

            xSemaphoreTake(s_state_lock, portMAX_DELAY);
            if (seq > s_done_seq) {
                s_done_seq = seq;
            }
            if (s_req_kind == ReqKind::None && s_precal_count == 0) {
                s_worker_busy = false;
            }
            xSemaphoreGive(s_state_lock);
        }
    }
}

void model_store_set_initial_slim(float slim_value)
{
    s_slim_target = clamp01(slim_value);
    if (s_state_lock != nullptr) {
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        s_info.slim_value = s_slim_target;
        xSemaphoreGive(s_state_lock);
    }
}

void model_store_init(void)
{
    ensure_locks();

    int max_diff = 0;
    const bool pie_ok = nam_riscv_self_test(&max_diff);
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.pie_self_test_ok = pie_ok;
    s_info.pie_self_test_diff = max_diff;
    xSemaphoreGive(s_state_lock);

    if (pie_ok) {
        ESP_LOGI(TAG, "nam_riscv Xesppie 3ch/8ch self-test PASS (max_lsb_diff=%d)", max_diff);
    } else {
        ESP_LOGE(TAG, "nam_riscv Xesppie 3ch/8ch self-test FAIL (max_lsb_diff=%d)", max_diff);
    }

    if (s_worker_task == nullptr) {
#if CONFIG_SPIRAM
        const uint32_t stack_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
        if (xTaskCreatePinnedToCoreWithCaps(model_worker_task, "model_worker", 32768, nullptr, 3, &s_worker_task, 0,
                                            stack_caps) != pdPASS) {
            xTaskCreatePinnedToCore(model_worker_task, "model_worker", 24576, nullptr, 3, &s_worker_task, 0);
        }
#else
        xTaskCreatePinnedToCore(model_worker_task, "model_worker", 24576, nullptr, 3, &s_worker_task, 0);
#endif
    }

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_req_kind = ReqKind::RestoreNvs;
    s_req_seq++;
    xSemaphoreGive(s_state_lock);
    xTaskNotifyGive(s_worker_task);
}

void model_store_get_info(model_store_info_t *out)
{
    if (out == nullptr) {
        return;
    }
    ensure_locks();
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    *out = s_info;
    xSemaphoreGive(s_state_lock);
}

const char *model_store_name(void)
{
    ensure_locks();
    return s_info.name;
}

esp_err_t model_store_request_load(const char *name)
{
    if (name == nullptr || name[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    ensure_locks();
    if (s_worker_task == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_req_kind = ReqKind::LoadByName;
    snprintf(s_req_name, sizeof(s_req_name), "%s", name);
    s_req_seq++;
    if (strcmp(name, "none") != 0) {
        s_info.loading = true;
        s_info.loading_pct = 0;
        snprintf(s_info.loading_stage, sizeof(s_info.loading_stage), "Queued %s...", name);
        s_info.has_error = false;
        snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", name);
    }
    xSemaphoreGive(s_state_lock);

    xTaskNotifyGive(s_worker_task);
    return ESP_OK;
}

esp_err_t model_store_request_step(int delta)
{
    if (delta == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    ensure_locks();
    if (s_worker_task == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_req_kind = ReqKind::StepDelta;
    s_req_delta = delta;
    s_req_seq++;
    s_info.loading = true;
    s_info.loading_pct = 0;
    snprintf(s_info.loading_stage, sizeof(s_info.loading_stage), "Scanning SD...");
    s_info.has_error = false;
    snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", delta > 0 ? "next..." : "previous...");
    xSemaphoreGive(s_state_lock);

    xTaskNotifyGive(s_worker_task);
    return ESP_OK;
}

esp_err_t model_store_request_slim(float slim_value)
{
    ensure_locks();
    if (s_worker_task == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    const float clamped = clamp01(slim_value);

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_slim_target = clamped;
    s_req_kind = ReqKind::SetSlim;
    s_req_seq++;
    if (s_info.loaded && s_info.is_slimmable) {
        s_info.loading = true;
        s_info.loading_pct = 5;
        snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", s_info.name);
        snprintf(s_info.loading_stage, sizeof(s_info.loading_stage), "Switching to %s...",
                 clamped < 0.5f ? "3ch LITE PIE" : "8ch FULL PIE");
    }
    xSemaphoreGive(s_state_lock);

    xTaskNotifyGive(s_worker_task);
    return ESP_OK;
}

static void wait_worker_seq(uint32_t wait_seq, uint32_t timeout_ms)
{
    const TickType_t t_start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - t_start) < pdMS_TO_TICKS(timeout_ms)) {
        uint32_t done = 0;
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        done = s_done_seq;
        xSemaphoreGive(s_state_lock);
        if (done >= wait_seq) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

int model_store_set_slim_sync(float slim_value)
{
    ensure_locks();
    if (s_worker_task == nullptr) {
        return 1;
    }
    const float clamped = clamp01(slim_value);
    uint32_t wait_seq = 0;

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_slim_target = clamped;
    s_req_kind = ReqKind::SetSlim;
    s_req_seq++;
    wait_seq = s_req_seq;
    xSemaphoreGive(s_state_lock);

    xTaskNotifyGive(s_worker_task);
    wait_worker_seq(wait_seq, 30000);

    model_store_info_t info = {};
    model_store_get_info(&info);
    if (info.loaded) {
        printf("slim %.2f (%s, %d ch, engine %s)\n", info.slim_value, info.slim_value < 0.5f ? "lite" : "full",
               info.channels, info.engine);
    } else {
        printf("slim %.2f (saved for next slimmable model)\n", info.slim_value);
    }
    return 0;
}

int model_store_list(void)
{
    TempModelFiles files(alloc_model_file_table());
    if (!files) {
        return 1;
    }
    const int count = model_store_scan_files(files.get(), MODEL_STORE_MAX_FILES);
    if (count < 0) {
        printf("sd card absent\n");
        return 1;
    }
    if (count == 0) {
        printf("no .nam/.namb files\n");
        return 0;
    }

    model_store_info_t cur = {};
    model_store_get_info(&cur);
    for (int i = 0; i < count; ++i) {
        const std::string full = std::string(SDCARD_MOUNT_POINT) + "/" + files[i];
        struct stat st = {};
        const unsigned long kb =
            (stat(full.c_str(), &st) == 0) ? static_cast<unsigned long>((st.st_size + 512) / 1024) : 0ul;
        const char mark = (cur.loaded && strcasecmp(cur.name, files[i]) == 0) ? '*' : ' ';
        printf("%c [%d] %s (%lu KB)\n", mark, i + 1, files[i], kb);
    }
    return 0;
}

static void print_model_summary(const model_store_info_t &info)
{
    if (info.loading) {
        printf("model loading: %s (%s)\n", info.pending_name, info.loading_stage);
        return;
    }
    if (!info.loaded) {
        if (info.has_error) {
            printf("model none (last error: %s)\n", info.error_msg);
        } else {
            printf("model none\n");
        }
        return;
    }
    printf("model %s\n", info.name);
    printf("  engine %s | arch %s | channels %d (slim %.2f) | weights %lu\n", info.engine, info.architecture,
           info.channels, info.slim_value, static_cast<unsigned long>(info.weight_count));
    printf("  p4cache %d | rms_error %.6f\n", info.from_p4cache ? 1 : 0, info.rms_error);
    printf("  sample_rate %.0f Hz | loudness %s%.2f dB | norm_gain %.2f dB | load_ms %.1f\n",
           info.sample_rate_hz > 0.0 ? info.sample_rate_hz : 48000.0, info.has_loudness ? "" : "n/a ",
           info.loudness_db, info.output_gain_db, info.load_ms);
    printf("  heap_internal %lu | heap_spiram %lu\n", static_cast<unsigned long>(info.heap_internal_free),
           static_cast<unsigned long>(info.heap_spiram_free));
}

int model_store_load(const char *name)
{
    ensure_locks();
    if (name == nullptr || name[0] == '\0') {
        model_store_info_t info = {};
        model_store_get_info(&info);
        print_model_summary(info);
        return 0;
    }

    char resolved[MODEL_STORE_NAME_MAX + 1] = "";
    if (strcmp(name, "none") == 0) {
        snprintf(resolved, sizeof(resolved), "none");
    } else {
        char *end = nullptr;
        const long idx = strtol(name, &end, 10);
        if (end != name && *end == '\0' && idx >= 1 && idx <= MODEL_STORE_MAX_FILES) {
            TempModelFiles files(alloc_model_file_table());
            if (!files) {
                return 1;
            }
            const int count = model_store_scan_files(files.get(), MODEL_STORE_MAX_FILES);
            if (count < 0) {
                printf("sd card absent\n");
                return 1;
            }
            if (idx > count) {
                printf("model index %ld out of range (1..%d)\n", idx, count);
                return 1;
            }
            snprintf(resolved, sizeof(resolved), "%s", files[idx - 1]);
        } else {
            if (!valid_model_filename(name)) {
                printf("usage: model [<file.nam|file.namb|index|none>]\n");
                return 1;
            }
            snprintf(resolved, sizeof(resolved), "%s", name);
        }
    }

    uint32_t wait_seq = 0;
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_req_kind = ReqKind::LoadByName;
    snprintf(s_req_name, sizeof(s_req_name), "%s", resolved);
    s_req_seq++;
    wait_seq = s_req_seq;
    if (strcmp(resolved, "none") != 0) {
        s_info.loading = true;
        s_info.loading_pct = 0;
        snprintf(s_info.loading_stage, sizeof(s_info.loading_stage), "Queued %s...", resolved);
        s_info.has_error = false;
        snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", resolved);
    }
    xSemaphoreGive(s_state_lock);

    xTaskNotifyGive(s_worker_task);
    wait_worker_seq(wait_seq, 45000);

    model_store_info_t info = {};
    model_store_get_info(&info);
    if (info.has_error) {
        printf("model rejected: %s\n", info.error_msg);
        return 1;
    }
    print_model_summary(info);
    return 0;
}

esp_err_t model_store_suspend_for_remote(char *saved_name_out, size_t len)
{
    ensure_locks();
    if (s_worker_task == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t wait_seq = 0;
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_precal_count = 0;
    s_req_kind = ReqKind::SuspendRemote;
    s_req_seq++;
    wait_seq = s_req_seq;
    xSemaphoreGive(s_state_lock);

    xTaskNotifyGive(s_worker_task);
    wait_worker_seq(wait_seq, 20000);

    if (saved_name_out != nullptr && len > 0) {
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        snprintf(saved_name_out, len, "%s", s_suspended_name);
        xSemaphoreGive(s_state_lock);
    }
    return ESP_OK;
}

esp_err_t model_store_request_precalibrate(const char *name, model_store_precal_done_fn cb, void *cb_ctx)
{
    if (!valid_model_filename(name)) {
        return ESP_ERR_INVALID_ARG;
    }
    ensure_locks();
    if (s_worker_task == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_precal_abort = false;
    s_precal_cb = cb;
    s_precal_cb_ctx = cb_ctx;
    bool exists = false;
    for (int i = 0; i < s_precal_count; ++i) {
        if (strcasecmp(s_precal_queue[i], name) == 0) {
            exists = true;
            break;
        }
    }
    if (!exists && s_precal_count < kPrecalQueueCap) {
        snprintf(s_precal_queue[s_precal_count], sizeof(s_precal_queue[0]), "%s", name);
        s_precal_count++;
    }
    xSemaphoreGive(s_state_lock);

    xTaskNotifyGive(s_worker_task);
    return ESP_OK;
}

void model_store_drain_remote_precal(void)
{
    ensure_locks();
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_precal_count = 0;
    s_precal_abort = true;
    xSemaphoreGive(s_state_lock);

    const TickType_t t0 = xTaskGetTickCount();
    while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(20000)) {
        bool busy = false;
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        busy = s_worker_busy || (s_req_kind != ReqKind::None);
        xSemaphoreGive(s_state_lock);
        if (!busy) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

esp_err_t model_store_resume_from_remote(const char *target_name, int restore_bypass, bool wait_sync)
{
    ensure_locks();
    if (s_worker_task == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    const char *resolved = (target_name != nullptr && target_name[0] != '\0') ? target_name : "none";

    uint32_t wait_seq = 0;
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_precal_count = 0;
    s_req_kind = ReqKind::ResumeRemote;
    snprintf(s_req_name, sizeof(s_req_name), "%s", resolved);
    s_req_restore_bypass = restore_bypass;
    s_req_seq++;
    wait_seq = s_req_seq;
    if (strcmp(resolved, "none") != 0) {
        s_info.loading = true;
        s_info.loading_pct = 0;
        snprintf(s_info.loading_stage, sizeof(s_info.loading_stage), "Queued %s...", resolved);
        s_info.has_error = false;
        snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", resolved);
    }
    xSemaphoreGive(s_state_lock);

    xTaskNotifyGive(s_worker_task);
    if (wait_sync) {
        wait_worker_seq(wait_seq, 45000);
    }
    return ESP_OK;
}
