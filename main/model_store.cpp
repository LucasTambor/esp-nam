#include "model_store.h"

#include "audio_task.h"
#include "board_audio.h"
#include "bsp/esp-bsp.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "nam_amp.h"
#include "namb.h"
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
#include <vector>

static const char *TAG = "model_store";
static constexpr const char *kNvsNamespace = "nam";
static constexpr const char *kNvsKey = "model";
static constexpr size_t kNameMax = 63;

static std::unique_ptr<nam::DSP> s_live;
static float s_gain_db = 0.0f;
static char s_name[kNameMax + 1] = "none";
static bool s_mounted = false;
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

static void log_heap(const char *step)
{
    ESP_LOGI(TAG, "%s heap internal %u spiram %u", step,
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
}

static void log_model(void)
{
    if (s_live && s_live->HasLoudness()) {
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
    return load_held(name);
}
