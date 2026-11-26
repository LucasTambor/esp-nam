#include "model_store.h"

#include "audio_task.h"
#include "board_audio.h"
#include "bsp/esp-bsp.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nam_amp.h"
#include "namb.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdcard.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <NAM/get_dsp.h>
#include <NAM/nam_file.h>
#include <namb/get_dsp_namb.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <strings.h>
#include <sys/stat.h>
#include <vector>

static const char *TAG = "model_store";
static constexpr const char *kNvsNamespace = "nam";
static constexpr const char *kNvsKey = "model";

enum class ReqKind : uint8_t {
    None = 0,
    RestoreNvs,
    LoadByName,
    StepDelta,
};

struct ParsedMeta {
    char architecture[40];
    int channels;
    int submodel_count;
    uint32_t weight_count;
    bool is_slimmable;
    bool has_fallback_loudness;
    double fallback_loudness;
};

static SemaphoreHandle_t s_state_lock = nullptr;
static TaskHandle_t s_worker_task = nullptr;
static std::unique_ptr<nam::DSP> s_live;
static model_store_info_t s_info = {};

static ReqKind s_req_kind = ReqKind::None;
static char s_req_name[MODEL_STORE_NAME_MAX + 1] = "";
static int s_req_delta = 0;
static uint32_t s_req_seq = 0;
static uint32_t s_done_seq = 0;

static void ensure_locks(void)
{
    if (s_state_lock == nullptr) {
        s_state_lock = xSemaphoreCreateMutex();
        snprintf(s_info.name, sizeof(s_info.name), "none");
        snprintf(s_info.architecture, sizeof(s_info.architecture), "none");
        s_info.heap_internal_free = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        s_info.heap_spiram_free = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    }
}

static void worker_yield(void)
{
    vTaskDelay(1);
}

static void log_heap(const char *step)
{
    ESP_LOGI(TAG, "%s heap internal %u spiram %u", step,
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
}

static bool valid_model_filename(const char *name, bool *is_namb_out)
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
    if (strcasecmp(dot, ".nam") == 0) {
        if (is_namb_out != nullptr) {
            *is_namb_out = false;
        }
        return true;
    }
    if (strcasecmp(dot, ".namb") == 0) {
        if (is_namb_out != nullptr) {
            *is_namb_out = true;
        }
        return true;
    }
    return false;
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

static int extract_arch_channels(const std::string &arch, const nlohmann::json &cfg)
{
    if (!cfg.is_object()) {
        return 0;
    }
    if (arch == "WaveNet" && cfg.contains("layers") && cfg["layers"].is_array()) {
        int max_ch = 0;
        for (const auto &layer : cfg["layers"]) {
            if (layer.is_object() && layer.contains("channels") && layer["channels"].is_number_integer()) {
                max_ch = std::max(max_ch, layer["channels"].get<int>());
            }
        }
        return max_ch;
    }
    if (arch == "LSTM" && cfg.contains("hidden_size") && cfg["hidden_size"].is_number_integer()) {
        return cfg["hidden_size"].get<int>();
    }
    if (arch == "ConvNet" && cfg.contains("channels") && cfg["channels"].is_number_integer()) {
        return cfg["channels"].get<int>();
    }
    if (arch == "Linear" && cfg.contains("receptive_field") && cfg["receptive_field"].is_number_integer()) {
        return cfg["receptive_field"].get<int>();
    }
    if (arch == "Sequential" && cfg.contains("models") && cfg["models"].is_array()) {
        return static_cast<int>(cfg["models"].size());
    }
    return 0;
}

static void inspect_nam_json(const nlohmann::json &j, ParsedMeta *meta)
{
    memset(meta, 0, sizeof(*meta));
    const std::string arch = j.value("architecture", std::string("Unknown"));

    if (arch == "SlimmableContainer" && j.contains("config") && j["config"].is_object() &&
        j["config"].contains("submodels") && j["config"]["submodels"].is_array() &&
        !j["config"]["submodels"].empty()) {
        const auto &subs = j["config"]["submodels"];
        meta->is_slimmable = true;
        meta->submodel_count = static_cast<int>(subs.size());
        uint32_t total_w = 0;
        for (const auto &sm : subs) {
            if (sm.is_object() && sm.contains("model") && sm["model"].is_object() &&
                sm["model"].contains("weights") && sm["model"]["weights"].is_array()) {
                total_w += static_cast<uint32_t>(sm["model"]["weights"].size());
            }
        }
        meta->weight_count = total_w;

        const auto &last_model = subs.back().at("model");
        const std::string inner_arch = last_model.value("architecture", std::string("WaveNet"));
        snprintf(meta->architecture, sizeof(meta->architecture), "Slimmable(%s)", inner_arch.c_str());
        if (last_model.contains("config")) {
            meta->channels = extract_arch_channels(inner_arch, last_model["config"]);
        }
        if (last_model.contains("metadata") && last_model["metadata"].is_object() &&
            last_model["metadata"].contains("loudness") && last_model["metadata"]["loudness"].is_number()) {
            meta->has_fallback_loudness = true;
            meta->fallback_loudness = last_model["metadata"]["loudness"].get<double>();
        }
        return;
    }

    snprintf(meta->architecture, sizeof(meta->architecture), "%s", arch.c_str());
    meta->submodel_count = 1;
    if (j.contains("weights") && j["weights"].is_array()) {
        meta->weight_count = static_cast<uint32_t>(j["weights"].size());
    }
    if (j.contains("config")) {
        meta->channels = extract_arch_channels(arch, j["config"]);
    }
}

static void inspect_namb_bytes(const uint8_t *data, size_t size, ParsedMeta *meta)
{
    memset(meta, 0, sizeof(*meta));
    meta->submodel_count = 1;
    if (size >= 84) {
        uint32_t wcount = 0;
        memcpy(&wcount, data + 16, sizeof(wcount));
        meta->weight_count = wcount;
        const uint8_t arch_id = data[80];
        switch (arch_id) {
        case 0:
            snprintf(meta->architecture, sizeof(meta->architecture), "Linear(.namb)");
            break;
        case 1:
            snprintf(meta->architecture, sizeof(meta->architecture), "ConvNet(.namb)");
            break;
        case 2:
            snprintf(meta->architecture, sizeof(meta->architecture), "LSTM(.namb)");
            if (size >= 89) {
                int32_t hidden = 0;
                memcpy(&hidden, data + 85, sizeof(hidden));
                meta->channels = hidden;
            }
            break;
        case 3:
            snprintf(meta->architecture, sizeof(meta->architecture), "WaveNet(.namb)");
            if (size >= 94) {
                int32_t ch = 0;
                memcpy(&ch, data + 90, sizeof(ch));
                meta->channels = ch;
            }
            break;
        default:
            snprintf(meta->architecture, sizeof(meta->architecture), "NAMB(%u)", static_cast<unsigned>(arch_id));
            break;
        }
    } else {
        snprintf(meta->architecture, sizeof(meta->architecture), "NAMB");
    }
}

static std::vector<uint8_t> read_binary_file(const char *path)
{
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        throw std::runtime_error("Cannot open file");
    }
    const std::streamsize file_size = file.tellg();
    if (file_size <= 0) {
        throw std::runtime_error("File is empty");
    }
    file.seekg(0, std::ios::beg);
    std::vector<uint8_t> data(static_cast<size_t>(file_size));
    file.read(reinterpret_cast<char *>(data.data()), file_size);
    if (!file) {
        throw std::runtime_error("File read failed");
    }
    return data;
}

static void apply_cleared_state(bool erase_nvs, const char *err_msg)
{
    if (audio_task_hold_nam()) {
        audio_task_release_nam(nullptr, 0.0f);
    }
    s_live.reset();
    if (erase_nvs) {
        nvs_erase_model();
    }

    const uint32_t free_int = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    const uint32_t free_psram = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.loaded = false;
    s_info.loading = false;
    s_info.has_loudness = false;
    s_info.is_slimmable = false;
    snprintf(s_info.name, sizeof(s_info.name), "none");
    s_info.pending_name[0] = '\0';
    snprintf(s_info.architecture, sizeof(s_info.architecture), "none");
    s_info.channels = 0;
    s_info.submodel_count = 0;
    s_info.weight_count = 0;
    s_info.sample_rate_hz = 0.0;
    s_info.loudness_db = 0.0f;
    s_info.output_gain_db = 0.0f;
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
        apply_cleared_state(true, nullptr);
        ESP_LOGI(TAG, "model cleared; heap internal %u spiram %u",
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
        return;
    }

    bool is_namb = false;
    if (!valid_model_filename(name, &is_namb)) {
        apply_cleared_state(clear_nvs_on_missing, "Invalid .nam/.namb filename");
        ESP_LOGW(TAG, "rejected invalid model name: %s", name);
        return;
    }

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.loading = true;
    s_info.has_error = false;
    s_info.error_msg[0] = '\0';
    snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", name);
    xSemaphoreGive(s_state_lock);

    if (sdcard_mount() != ESP_OK) {
        apply_cleared_state(false, "SD card absent");
        ESP_LOGW(TAG, "cannot load %s: SD card absent", name);
        return;
    }

    const std::string path_str = std::string(BSP_SD_MOUNT_POINT) + "/" + name;
    const char *path = path_str.c_str();
    struct stat st = {};
    if (stat(path, &st) != 0 || S_ISDIR(st.st_mode)) {
        apply_cleared_state(clear_nvs_on_missing, "File not found on SD");
        ESP_LOGW(TAG, "model absent on SD: %s", path);
        return;
    }

    /* Release previous model before parsing the next one so peak PSRAM never doubles. */
    if (audio_task_hold_nam()) {
        audio_task_release_nam(nullptr, 0.0f);
    }
    s_live.reset();
    log_heap("before load");

    const int64_t t0 = esp_timer_get_time();
    ParsedMeta meta = {};
    std::unique_ptr<nam::DSP> next;

    try {
        if (is_namb) {
            std::vector<uint8_t> raw = read_binary_file(path);
            inspect_namb_bytes(raw.data(), raw.size(), &meta);
            worker_yield();
            next = nam::get_dsp_namb(raw.data(), raw.size());
        } else {
            {
                nlohmann::json j = nam::validate_nam_file(std::filesystem::path(path));
                inspect_nam_json(j, &meta);
                worker_yield();

                nam::dspData data;
                nam::DspLoadOptions opts;
                opts.prewarm = false;
                next = nam::get_dsp(j, data, opts);
            }
            worker_yield();
        }

        if (!next) {
            throw std::runtime_error("Factory returned null DSP");
        }
        if (!next->HasLoudness() && meta.has_fallback_loudness) {
            next->SetLoudness(meta.fallback_loudness);
        }

        nam_amp_prepare(*next, static_cast<double>(BOARD_AUDIO_SAMPLE_RATE_HZ), BOARD_AUDIO_BLOCK_FRAMES, worker_yield);
    } catch (const std::exception &err) {
        ESP_LOGE(TAG, "load %s failed: %s", name, err.what());
        apply_cleared_state(true, err.what());
        return;
    }

    const int64_t t1 = esp_timer_get_time();
    const float load_ms = static_cast<float>((t1 - t0) / 1000.0);
    const bool has_loud = next->HasLoudness();
    const float loud_db = has_loud ? static_cast<float>(next->GetLoudness()) : 0.0f;
    const float out_gain_db = nam_amp_output_gain_db(*next);
    const double sr_hz = next->GetExpectedSampleRate();

    /* Milestone 3 keeps live audio in bypass while holding the parsed DSP resident. */
    if (audio_task_hold_nam()) {
        audio_task_release_nam(nullptr, 0.0f);
    }
    s_live = std::move(next);
    nvs_write_model(name);

    const uint32_t free_int = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    const uint32_t free_psram = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.loaded = true;
    s_info.loading = false;
    s_info.has_error = false;
    s_info.error_msg[0] = '\0';
    s_info.has_loudness = has_loud;
    s_info.is_slimmable = meta.is_slimmable;
    snprintf(s_info.name, sizeof(s_info.name), "%s", name);
    s_info.pending_name[0] = '\0';
    snprintf(s_info.architecture, sizeof(s_info.architecture), "%s", meta.architecture);
    s_info.channels = meta.channels;
    s_info.submodel_count = meta.submodel_count;
    s_info.weight_count = meta.weight_count;
    s_info.sample_rate_hz = sr_hz;
    s_info.loudness_db = loud_db;
    s_info.output_gain_db = out_gain_db;
    s_info.load_ms = load_ms;
    s_info.heap_internal_free = free_int;
    s_info.heap_spiram_free = free_psram;
    xSemaphoreGive(s_state_lock);

    ESP_LOGI(TAG,
             "loaded \"%s\" | arch %s | ch %d | submodels %d | weights %lu | sr %.0f Hz | loudness %s%.2f dB | "
             "out_gain %.2f dB | %.1f ms | heap internal %u spiram %u (bypass stays active in M3)",
             name, meta.architecture, meta.channels, meta.submodel_count,
             static_cast<unsigned long>(meta.weight_count), sr_hz > 0.0 ? sr_hz : 48000.0,
             has_loud ? "" : "n/a ", loud_db, out_gain_db, load_ms, static_cast<unsigned>(free_int),
             static_cast<unsigned>(free_psram));
}

int model_store_scan_files(char names[][MODEL_STORE_NAME_MAX + 1], int max_files)
{
    if (names == nullptr || max_files <= 0) {
        return 0;
    }
    if (sdcard_mount() != ESP_OK) {
        return -1;
    }
    DIR *dir = opendir(BSP_SD_MOUNT_POINT);
    if (dir == nullptr) {
        return -1;
    }

    int count = 0;
    while (struct dirent *entry = readdir(dir)) {
        if (!valid_model_filename(entry->d_name, nullptr)) {
            continue;
        }
        const std::string full = std::string(BSP_SD_MOUNT_POINT) + "/" + entry->d_name;
        struct stat st = {};
        if (stat(full.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) {
            continue;
        }
        if (count < max_files) {
            const size_t nlen = strlen(entry->d_name);
            memcpy(names[count], entry->d_name, nlen + 1);
            count++;
        }
    }
    closedir(dir);

    /* Insertion sort (case-insensitive) over <= 64 filenames. */
    for (int i = 1; i < count; ++i) {
        char key[MODEL_STORE_NAME_MAX + 1];
        memcpy(key, names[i], sizeof(key));
        int j = i - 1;
        while (j >= 0 && strcasecmp(names[j], key) > 0) {
            memcpy(names[j + 1], names[j], sizeof(key));
            --j;
        }
        memcpy(names[j + 1], key, sizeof(key));
    }
    return count;
}

static void perform_step(int delta)
{
    static char files[MODEL_STORE_MAX_FILES][MODEL_STORE_NAME_MAX + 1];
    const int count = model_store_scan_files(files, MODEL_STORE_MAX_FILES);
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

static void model_worker_task(void *arg)
{
    (void)arg;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        while (true) {
            ReqKind kind = ReqKind::None;
            char target[MODEL_STORE_NAME_MAX + 1] = "";
            int delta = 0;
            uint32_t seq = 0;

            xSemaphoreTake(s_state_lock, portMAX_DELAY);
            kind = s_req_kind;
            snprintf(target, sizeof(target), "%s", s_req_name);
            delta = s_req_delta;
            seq = s_req_seq;
            s_req_kind = ReqKind::None;
            xSemaphoreGive(s_state_lock);

            if (kind == ReqKind::None) {
                break;
            }

            if (kind == ReqKind::RestoreNvs) {
                char stored[MODEL_STORE_NAME_MAX + 1] = "";
                if (nvs_read_model(stored)) {
                    if (valid_model_filename(stored, nullptr)) {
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
            }

            xSemaphoreTake(s_state_lock, portMAX_DELAY);
            if (seq > s_done_seq) {
                s_done_seq = seq;
            }
            xSemaphoreGive(s_state_lock);
        }
    }
}

void model_store_init(void)
{
    ensure_locks();
    nam::namb_init();

    if (s_worker_task == nullptr) {
        /* Internal SRAM stack keeps NVS flash writes and SDMMC DMA transfers safe. */
        xTaskCreatePinnedToCore(model_worker_task, "model_worker", 16384, nullptr, 3, &s_worker_task, 0);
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
    s_info.has_error = false;
    snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", delta > 0 ? "next..." : "previous...");
    xSemaphoreGive(s_state_lock);

    xTaskNotifyGive(s_worker_task);
    return ESP_OK;
}

int model_store_list(void)
{
    static char files[MODEL_STORE_MAX_FILES][MODEL_STORE_NAME_MAX + 1];
    const int count = model_store_scan_files(files, MODEL_STORE_MAX_FILES);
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
        const std::string full = std::string(BSP_SD_MOUNT_POINT) + "/" + files[i];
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
        printf("model loading: %s\n", info.pending_name);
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
    printf("  arch %s | channels %d | submodels %d | weights %lu\n", info.architecture, info.channels,
           info.submodel_count, static_cast<unsigned long>(info.weight_count));
    printf("  sample_rate %.0f Hz | loudness %s%.2f dB | out_gain %.2f dB | load_ms %.1f\n",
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
        /* Allow 1-based numeric index from `models` output (e.g. `model 1`). */
        char *end = nullptr;
        const long idx = strtol(name, &end, 10);
        if (end != name && *end == '\0' && idx >= 1 && idx <= MODEL_STORE_MAX_FILES) {
            static char files[MODEL_STORE_MAX_FILES][MODEL_STORE_NAME_MAX + 1];
            const int count = model_store_scan_files(files, MODEL_STORE_MAX_FILES);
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
            if (!valid_model_filename(name, nullptr)) {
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
        s_info.has_error = false;
        snprintf(s_info.pending_name, sizeof(s_info.pending_name), "%s", resolved);
    }
    xSemaphoreGive(s_state_lock);

    xTaskNotifyGive(s_worker_task);

    const TickType_t t_start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - t_start) < pdMS_TO_TICKS(30000)) {
        uint32_t done = 0;
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        done = s_done_seq;
        xSemaphoreGive(s_state_lock);
        if (done >= wait_seq) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    model_store_info_t info = {};
    model_store_get_info(&info);
    if (info.has_error) {
        printf("model rejected: %s\n", info.error_msg);
        return 1;
    }
    print_model_summary(info);
    return 0;
}
