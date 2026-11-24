#include "model_store.h"

#include "audio_task.h"
#include "board_audio.h"
#include "bsp/m5stack_core_s3.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "nam_amp.h"
#include "nam_a2_full_s3_native.hpp"
#include "namb.h"
#include "namb_s3_loader.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <namb/get_dsp_namb.h>

#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <exception>
#include <fstream>
#include <memory>
#include <unistd.h>
#include <vector>

static const char *TAG = "model_store";
static constexpr const char *kNvsNamespace = "nam";
static constexpr const char *kNvsKey = "model";
static constexpr size_t kNameMax = 63;

static std::unique_ptr<nam::DSP> s_live;
static nam_bfp::A2FullS3Native s_engine(false);
static bool s_native_live = false;
static float s_gain_db = 0.0f;
static char s_name[kNameMax + 1] = "none";
static bool s_mounted = false;
static bool s_pie_checked = false;
static SemaphoreHandle_t s_load_lock = nullptr;

struct LoadLock {
    LoadLock()
    {
        if (s_load_lock == nullptr) {
            s_load_lock = xSemaphoreCreateMutex();
        }
        xSemaphoreTake(s_load_lock, portMAX_DELAY);
    }
    ~LoadLock()
    {
        xSemaphoreGive(s_load_lock);
    }
};

extern "C" bool pedalboard_nam_residual_check();

static void log_heap(const char *step)
{
    ESP_LOGI(TAG, "%s heap internal %u spiram %u", step,
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
}

static void log_model(void)
{
    if (s_native_live) {
        ESP_LOGI(TAG, "S3 model %s. Output gain %.2f dB.", s_name, s_gain_db);
    } else if (s_live && s_live->HasLoudness()) {
        ESP_LOGI(TAG, "model %s loudness %.2f dB. Output gain %.2f dB.", s_name, s_live->GetLoudness(), s_gain_db);
    } else if (s_live) {
        ESP_LOGI(TAG, "model %s has no loudness. Output gain %.2f dB.", s_name, s_gain_db);
    } else {
        ESP_LOGI(TAG, "no model. Bypass on.");
    }
}

static bool namb_filename(const char *name)
{
    if (name == nullptr || name[0] == '\0' || name[0] == '.') {
        return false;
    }
    const size_t length = strlen(name);
    if (length < 6 || length > kNameMax) {
        return false;
    }
    if (strchr(name, '/') != nullptr || strchr(name, '\\') != nullptr) {
        return false;
    }
    const char *ext = name + length - 5;
    return ext[0] == '.' && (ext[1] == 'n' || ext[1] == 'N') && (ext[2] == 'a' || ext[2] == 'A') &&
           (ext[3] == 'm' || ext[3] == 'M') && (ext[4] == 'b' || ext[4] == 'B');
}

static void remember(const char *name, float gain_db)
{
    s_gain_db = gain_db;
    snprintf(s_name, sizeof(s_name), "%s", name);
}

static bool mount_card(void)
{
    if (s_mounted) {
        return true;
    }
    const esp_err_t err = bsp_sdcard_mount();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD mount failed: %s", esp_err_to_name(err));
        return false;
    }
    s_mounted = true;
    ESP_LOGI(TAG, "SD mounted at %s.", BSP_SD_MOUNT_POINT);
    return true;
}

static std::vector<uint8_t> read_file_bytes(const char *path)
{
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        throw std::runtime_error("Cannot open NAMB file");
    }
    const std::streamsize file_size = file.tellg();
    if (file_size <= 0) {
        throw std::runtime_error("NAMB file empty");
    }
    file.seekg(0, std::ios::beg);
    std::vector<uint8_t> data(static_cast<size_t>(file_size));
    file.read(reinterpret_cast<char *>(data.data()), file_size);
    if (!file) {
        throw std::runtime_error("NAMB read failed");
    }
    return data;
}

static bool ensure_pie(void)
{
    if (s_pie_checked) {
        return true;
    }
    if (!pedalboard_nam_residual_check()) {
        ESP_LOGE(TAG, "S3 residual check failed");
        return false;
    }
    s_pie_checked = true;
    return true;
}

static float native_gain_db(const namb_s3_image &image)
{
    if (image.has_loudness != 0) {
        return -18.0f - image.loudness_db;
    }
    return 0.0f;
}

static uint8_t *read_cache(const char *path)
{
    FILE *file = fopen(path, "rb");
    if (file == nullptr) {
        return nullptr;
    }
    uint8_t *data = static_cast<uint8_t *>(
        heap_caps_malloc(nam_bfp::A2FullS3Native::kPreparedFileSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (data == nullptr) {
        fclose(file);
        return nullptr;
    }
    const size_t got = fread(data, 1, nam_bfp::A2FullS3Native::kPreparedFileSize, file);
    const int extra = fgetc(file);
    const bool ok = got == nam_bfp::A2FullS3Native::kPreparedFileSize && extra == EOF && ferror(file) == 0;
    fclose(file);
    if (!ok) {
        heap_caps_free(data);
        return nullptr;
    }
    return data;
}

static void save_cache(const char *path, const uint8_t *data)
{
    char temp[192];
    snprintf(temp, sizeof(temp), "%s.tmp", path);
    FILE *file = fopen(temp, "wb");
    if (file == nullptr) {
        ESP_LOGW(TAG, "cache create failed: %s", temp);
        return;
    }
    bool ok = fwrite(data, 1, nam_bfp::A2FullS3Native::kPreparedFileSize, file) ==
              nam_bfp::A2FullS3Native::kPreparedFileSize;
    ok = fflush(file) == 0 && ok;
    if (ok) {
        ok = fsync(fileno(file)) == 0;
    }
    ok = fclose(file) == 0 && ok;
    if (!ok || rename(temp, path) != 0) {
        unlink(temp);
        ESP_LOGW(TAG, "cache write failed: %s", path);
        return;
    }
    ESP_LOGI(TAG, "wrote %s", path);
}

static bool cache_matches(const uint8_t *prepared, const uint8_t *model)
{
    return memcmp(prepared, model, nam_bfp::A2FullS3Native::kFileSize) == 0 &&
           nam_bfp::A2FullS3Native::validate_prepared(prepared, nam_bfp::A2FullS3Native::kPreparedFileSize);
}

static bool activate_native(const uint8_t *prepared, size_t prepared_size, float gain_db, const char *name)
{
    char error[160] = {};
    if (!s_engine.load_namb(prepared, prepared_size, error, sizeof(error))) {
        ESP_LOGE(TAG, "load_namb: %s", error[0] != '\0' ? error : "failed");
        s_native_live = false;
        s_live.reset();
        audio_task_release_nam(nullptr, 0.0f);
        remember("none", 0.0f);
        return false;
    }
    s_live.reset();
    s_native_live = true;
    audio_task_release_native(&s_engine, gain_db);
    remember(name, gain_db);
    log_model();
    return true;
}

static bool tune_native(const uint8_t *model, const char *cache_path, float gain_db, const char *name)
{
    uint8_t *prepared = static_cast<uint8_t *>(
        heap_caps_malloc(nam_bfp::A2FullS3Native::kPreparedFileSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (prepared == nullptr) {
        ESP_LOGE(TAG, "PSRAM allocation failed");
        return false;
    }
    memcpy(prepared, model, nam_bfp::A2FullS3Native::kFileSize);
    nam_bfp::A2FullS3Native::TuningOptions options;
    options.max_trials = 96;
    options.target_peak = 0.001;
    options.probe_gain = 1.0f;
    options.float_block_frames = 64;
    options.native_split_layer = static_cast<uint32_t>(nam_bfp::A2FullS3Native::kStageSplitLayer);
    nam_bfp::A2FullS3Native::TuningReport report;
    char error[160] = {};
    ESP_LOGI(TAG, "tuning %s", name);
    log_heap("before tune");
    const int64_t t0 = esp_timer_get_time();
    const bool tuned = nam_bfp::A2FullS3Native::prepare_tuned(
        prepared, nam_bfp::A2FullS3Native::kFileSize, prepared + nam_bfp::A2FullS3Native::kFileSize, options, report,
        error, sizeof(error));
    const int64_t t1 = esp_timer_get_time();
    if (!tuned || !nam_bfp::A2FullS3Native::validate_prepared(prepared, nam_bfp::A2FullS3Native::kPreparedFileSize)) {
        ESP_LOGE(TAG, "tune failed: %s", error[0] != '\0' ? error : "invalid trailer");
        heap_caps_free(prepared);
        return false;
    }
    ESP_LOGI(TAG, "tuned %s in %.1f s. peak %.6f rms %.6f trials %u target %s", name, (t1 - t0) / 1.0e6, report.peak,
             report.rms, static_cast<unsigned>(report.trials), report.target_met ? "met" : "missed");
    save_cache(cache_path, prepared);
    const bool loaded =
        activate_native(prepared, nam_bfp::A2FullS3Native::kPreparedFileSize, gain_db, name);
    heap_caps_free(prepared);
    return loaded;
}

static bool open_native(const char *name, const std::vector<uint8_t> &file, const namb_s3_image &image)
{
    if (!ensure_pie()) {
        return false;
    }
    const float gain_db = native_gain_db(image);
    char cache_path[160];
    snprintf(cache_path, sizeof(cache_path), "%s/%s.s3cache", BSP_SD_MOUNT_POINT, name);

    if (image.prepared != 0 && file.size() == nam_bfp::A2FullS3Native::kPreparedFileSize &&
        nam_bfp::A2FullS3Native::validate_prepared(file.data(), file.size())) {
        ESP_LOGI(TAG, "%s is a prepared S3 model", name);
        return activate_native(file.data(), file.size(), gain_db, name);
    }

    uint8_t *cached = read_cache(cache_path);
    if (cached != nullptr && cache_matches(cached, image.data)) {
        ESP_LOGI(TAG, "cache hit %s", cache_path);
        const bool loaded =
            activate_native(cached, nam_bfp::A2FullS3Native::kPreparedFileSize, gain_db, name);
        heap_caps_free(cached);
        return loaded;
    }
    heap_caps_free(cached);
    return tune_native(image.data, cache_path, gain_db, name);
}

static std::unique_ptr<nam::DSP> open_fallback(const uint8_t *data, size_t size, const char *name, float *gain_db)
{
    log_heap("before fallback");
    const int64_t t0 = esp_timer_get_time();
    std::unique_ptr<nam::DSP> dsp = nam::get_dsp_namb(data, size);
    if (!dsp) {
        throw std::runtime_error("get_dsp_namb returned empty");
    }
    const esp_task_wdt_config_t paused = {
        .timeout_ms = 5000,
        .idle_core_mask = 0,
        .trigger_panic = false,
    };
    esp_task_wdt_deinit();
    dsp->Reset(48000.0, BOARD_AUDIO_BLOCK_FRAMES);
    esp_task_wdt_init(&paused);
    const int64_t t1 = esp_timer_get_time();
    *gain_db = nam_amp_output_gain_db(*dsp);
    log_heap("after fallback");
    ESP_LOGI(TAG, "fallback load+Reset %s in %.1f ms", name, (t1 - t0) / 1000.0);
    return dsp;
}

static bool nvs_read(char *out)
{
    nvs_handle_t handle;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    size_t length = kNameMax + 1;
    const esp_err_t err = nvs_get_str(handle, kNvsKey, out, &length);
    nvs_close(handle);
    return err == ESP_OK;
}

static void nvs_write(const char *name)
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

static void nvs_erase(void)
{
    nvs_handle_t handle;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) {
        return;
    }
    nvs_erase_key(handle, kNvsKey);
    nvs_commit(handle);
    nvs_close(handle);
}

static void publish_fallback(std::unique_ptr<nam::DSP> next, float gain_db, const char *name)
{
    s_native_live = false;
    audio_task_release_nam(next.get(), gain_db);
    s_live = std::move(next);
    remember(name, gain_db);
    log_model();
}

static void clear_model(void)
{
    LoadLock lock;
    if (!audio_task_hold_nam()) {
        printf("model busy\n");
        return;
    }
    s_live.reset();
    s_native_live = false;
    audio_task_release_nam(nullptr, 0.0f);
    remember("none", 0.0f);
    nvs_erase();
    audio_task_set_bypass(1);
    log_model();
}

static int load_held(const char *name)
{
    char path[96];
    snprintf(path, sizeof(path), "%s/%s", BSP_SD_MOUNT_POINT, name);
    std::vector<uint8_t> file;
    try {
        file = read_file_bytes(path);
    } catch (const std::exception &err) {
        printf("model rejected: %s\n", err.what());
        audio_task_release_nam(nullptr, 0.0f);
        remember("none", 0.0f);
        nvs_erase();
        audio_task_set_bypass(1);
        return 1;
    }

    namb_s3_image image = {};
    char error[160] = {};
    const int kind = namb_s3_convert(file.data(), file.size(), &image, error, sizeof(error));
    if (kind == NAMB_S3_ERROR) {
        printf("model rejected: %s\n", error[0] != '\0' ? error : "NAMB error");
        heap_caps_free(image.data);
        audio_task_release_nam(nullptr, 0.0f);
        s_native_live = false;
        s_live.reset();
        remember("none", 0.0f);
        nvs_erase();
        audio_task_set_bypass(1);
        return 1;
    }
    if (kind == NAMB_S3_OK) {
        const bool loaded = open_native(name, file, image);
        heap_caps_free(image.data);
        if (!loaded) {
            printf("model rejected: S3 load failed\n");
            s_native_live = false;
            s_live.reset();
            audio_task_release_nam(nullptr, 0.0f);
            remember("none", 0.0f);
            nvs_erase();
            audio_task_set_bypass(1);
            log_model();
            return 1;
        }
        nvs_write(name);
        audio_task_set_bypass(0);
        printf("model %s\n", s_name);
        return 0;
    }

    heap_caps_free(image.data);
    try {
        float gain_db = 0.0f;
        std::unique_ptr<nam::DSP> next = open_fallback(file.data(), file.size(), name, &gain_db);
        publish_fallback(std::move(next), gain_db, name);
        nvs_write(name);
        audio_task_set_bypass(0);
        printf("model %s\n", s_name);
        return 0;
    } catch (const std::exception &err) {
        printf("model rejected: %s\n", err.what());
        audio_task_release_nam(nullptr, 0.0f);
        s_native_live = false;
        s_live.reset();
        remember("none", 0.0f);
        nvs_erase();
        audio_task_set_bypass(1);
        log_model();
        return 1;
    }
}

bool model_store_prepare(void)
{
    nam::namb_init();

    char stored[kNameMax + 1] = "";
    bool has_stored = nvs_read(stored);

    if (has_stored && !namb_filename(stored)) {
        ESP_LOGW(TAG, "stored model %s is not .namb. Clearing NVS.", stored);
        nvs_erase();
        has_stored = false;
    }

    LoadLock lock;
    if (has_stored && mount_card()) {
        char path[96];
        snprintf(path, sizeof(path), "%s/%s", BSP_SD_MOUNT_POINT, stored);
        std::ifstream probe(path, std::ios::binary);
        if (probe.good()) {
            if (!audio_task_hold_nam()) {
                ESP_LOGW(TAG, "stored model %s busy.", stored);
            } else if (load_held(stored) == 0) {
                return true;
            }
        } else {
            ESP_LOGW(TAG, "stored model %s not on card.", stored);
        }
    } else if (has_stored) {
        ESP_LOGW(TAG, "stored model %s but SD absent.", stored);
    }

    remember("none", 0.0f);
    log_model();
    return false;
}

const char *model_store_name(void)
{
    return s_name;
}

int model_store_list(void)
{
    if (!mount_card()) {
        printf("sd card absent\n");
        return 1;
    }
    DIR *dir = opendir(BSP_SD_MOUNT_POINT);
    if (dir == nullptr) {
        printf("sd card unreadable\n");
        return 1;
    }
    int count = 0;
    while (struct dirent *entry = readdir(dir)) {
        if (!namb_filename(entry->d_name)) {
            continue;
        }
        printf("%s\n", entry->d_name);
        count++;
    }
    closedir(dir);
    if (count == 0) {
        printf("no .namb files\n");
    }
    return 0;
}

int model_store_load(const char *name)
{
    if (name == nullptr) {
        printf("model %s\n", s_name);
        return 0;
    }
    if (strcmp(name, "none") == 0) {
        clear_model();
        printf("model none\n");
        return 0;
    }
    if (!namb_filename(name)) {
        printf("model <file.namb|none>\n");
        return 1;
    }
    if (!mount_card()) {
        printf("sd card absent\n");
        return 1;
    }
    char path[96];
    snprintf(path, sizeof(path), "%s/%s", BSP_SD_MOUNT_POINT, name);
    std::ifstream probe(path, std::ios::binary);
    if (!probe.good()) {
        printf("model absent: %s\n", name);
        return 1;
    }
    LoadLock lock;
    if (!audio_task_hold_nam()) {
        printf("model busy\n");
        return 1;
    }
    s_live.reset();
    s_native_live = false;
    return load_held(name);
}
