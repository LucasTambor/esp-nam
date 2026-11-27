#include "model_store.h"

#include "a2_lite_p4.h"
#include "audio_task.h"
#include "board_audio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nam_amp.h"
#ifdef CONFIG_ESP_NAM_P4_PIE
#include "nam_p4.h"
#endif
#include "namb.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdcard.h"
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <NAM/container.h>
#include <NAM/get_dsp.h>
#include <NAM/nam_file.h>
#include <NAM/slimmable.h>
#include <NAM/wavenet/a2_fast.h>
#include <namb/get_dsp_namb.h>
#include <namb/namb_format.h>

#include <algorithm>
#include <cctype>
#include <cmath>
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
static constexpr int kMaxSubmodels = 8;
#ifdef CONFIG_ESP_NAM_P4_PIE
static constexpr uint32_t kA2FullWeightCount = 12146u;
#endif

enum class ReqKind : uint8_t {
    None = 0,
    RestoreNvs,
    LoadByName,
    StepDelta,
    SetSlim,
};

struct SubmodelMeta {
    double max_value;
    int channels;
    bool has_loudness;
    double loudness;
};

struct ParsedMeta {
    char architecture[40];
    int channels;
    int submodel_count;
    uint32_t weight_count;
    bool is_slimmable;
    bool has_fallback_loudness;
    double fallback_loudness;
    SubmodelMeta subs[kMaxSubmodels];
};

struct EngineBuildOutcome {
    bool is_p4_pie = false;
    bool from_p4cache = false;
    float rms_error = 0.0f;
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

using TempModelFiles = std::unique_ptr<ModelFileRow[], HeapCapsDeleter>;

static SemaphoreHandle_t s_state_lock = nullptr;
static SemaphoreHandle_t s_catalog_lock = nullptr;
static TaskHandle_t s_worker_task = nullptr;
static std::unique_ptr<nam::DSP> s_live;
static ParsedMeta s_live_meta = {};
static model_store_info_t s_info = {};
static ModelFileRow *s_catalog_files = nullptr;
static int s_catalog_count = -2;
static uint32_t s_catalog_gen = 0;

static ReqKind s_req_kind = ReqKind::None;
static char s_req_name[MODEL_STORE_NAME_MAX + 1] = "";
static int s_req_delta = 0;
static float s_slim_target = 1.0f;
static uint32_t s_req_seq = 0;
static uint32_t s_done_seq = 0;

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

#ifdef CONFIG_ESP_NAM_P4_PIE
static bool read_p4cache_file(const std::string &cache_path, NamP4CalibrationBlob *out)
{
    FILE *fp = fopen(cache_path.c_str(), "rb");
    if (fp == nullptr) {
        return false;
    }
    const size_t n = fread(out, 1, sizeof(*out), fp);
    fclose(fp);
    return n == sizeof(*out) && out->magic == NAM_P4_CACHE_MAGIC && out->version == NAM_P4_CACHE_VERSION;
}

static void write_p4cache_file(const std::string &cache_path, const NamP4CalibrationBlob &blob)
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
#endif /* CONFIG_ESP_NAM_P4_PIE */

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
        int idx = 0;
        for (const auto &sm : subs) {
            if (!sm.is_object() || !sm.contains("model") || !sm["model"].is_object()) {
                continue;
            }
            const auto &m = sm["model"];
            if (m.contains("weights") && m["weights"].is_array()) {
                total_w += static_cast<uint32_t>(m["weights"].size());
            }
            if (idx < kMaxSubmodels) {
                meta->subs[idx].max_value = sm.value("max_value", 1.0);
                const std::string ia = m.value("architecture", std::string("WaveNet"));
                meta->subs[idx].channels = m.contains("config") ? extract_arch_channels(ia, m["config"]) : 0;
                if (m.contains("metadata") && m["metadata"].is_object() && m["metadata"].contains("loudness") &&
                    m["metadata"]["loudness"].is_number()) {
                    meta->subs[idx].has_loudness = true;
                    meta->subs[idx].loudness = m["metadata"]["loudness"].get<double>();
                }
                idx++;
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

static int resolve_slim_submodel_index(const ParsedMeta &meta, float slim_val)
{
    const int n = std::min(meta.submodel_count, kMaxSubmodels);
    if (n <= 0) {
        return 0;
    }
    int sel = n - 1;
    for (int i = 0; i < n; ++i) {
        if (static_cast<double>(slim_val) < meta.subs[i].max_value) {
            sel = i;
            break;
        }
    }
    return sel;
}

static nam::ModelMetadata extract_json_metadata(const nlohmann::json &j)
{
    nam::ModelMetadata meta;
    meta.version = j.value("version", std::string("0.7.0"));
    meta.sample_rate = nam::get_sample_rate_from_nam_file(j);
    if (j.contains("metadata") && j["metadata"].is_object()) {
        const auto &md = j["metadata"];
        if (md.contains("loudness") && md["loudness"].is_number()) {
            meta.loudness = md["loudness"].get<double>();
        }
        if (md.contains("input_level_dbu") && md["input_level_dbu"].is_number()) {
            meta.input_level = md["input_level_dbu"].get<double>();
        }
        if (md.contains("output_level_dbu") && md["output_level_dbu"].is_number()) {
            meta.output_level = md["output_level_dbu"].get<double>();
        }
    }
    return meta;
}

static void apply_json_metadata(nam::DSP &dsp, const nam::ModelMetadata &meta)
{
    if (meta.loudness.has_value()) {
        dsp.SetLoudness(meta.loudness.value());
    }
    if (meta.input_level.has_value()) {
        dsp.SetInputLevel(meta.input_level.value());
    }
    if (meta.output_level.has_value()) {
        dsp.SetOutputLevel(meta.output_level.value());
    }
}

#ifdef CONFIG_ESP_NAM_P4_PIE
static std::unique_ptr<nam::DSP> instantiate_p4_a2_with_cache(std::vector<float> weights, double sample_rate,
                                                              const std::string &model_path,
                                                              EngineBuildOutcome *outcome)
{
    const std::string cache_path = model_path + ".p4cache";
    NamP4CalibrationBlob cached{};
    const bool had_file = read_p4cache_file(cache_path, &cached);
    if (had_file) {
        set_loading_stage(70, "Restoring .p4cache");
    }

    NamP4CalibrationBlob produced{};
    auto dsp = nam_p4_create_a2_full(std::move(weights), sample_rate, had_file ? &cached : nullptr, &produced,
                                     worker_yield, on_loading_progress);

    const bool cache_matched = had_file && (cached.weights_crc32 == produced.weights_crc32);
    if (!cache_matched) {
        write_p4cache_file(cache_path, produced);
    }

    outcome->is_p4_pie = true;
    outcome->from_p4cache = cache_matched;
    outcome->rms_error = produced.rms_error;
    return dsp;
}
#endif /* CONFIG_ESP_NAM_P4_PIE */

static std::unique_ptr<nam::DSP> build_nam_dsp_from_json(const nlohmann::json &j, const std::string &model_path,
                                                         float slim_val, ParsedMeta *meta, EngineBuildOutcome *outcome)
{
    const std::string arch = j.value("architecture", std::string(""));
    nam::ModelMetadata top_meta = extract_json_metadata(j);

    /* For SlimmableContainer, instantiate ONLY the active submodel so internal SRAM holds one engine. */
    if (arch == "SlimmableContainer" && j.contains("config") && j["config"].is_object() &&
        j["config"].contains("submodels") && j["config"]["submodels"].is_array() &&
        !j["config"]["submodels"].empty()) {
        nam::verify_config_version(top_meta.version);
        const auto &subs_json = j["config"]["submodels"];
        const int sel = resolve_slim_submodel_index(*meta, slim_val);
        const int clamped_sel = std::clamp(sel, 0, static_cast<int>(subs_json.size()) - 1);
        const auto &active_json = subs_json[clamped_sel].at("model");

        if (clamped_sel < kMaxSubmodels && meta->subs[clamped_sel].channels > 0) {
            meta->channels = meta->subs[clamped_sel].channels;
        }
        auto dsp = build_nam_dsp_from_json(active_json, model_path, slim_val, meta, outcome);
        if (clamped_sel < kMaxSubmodels && meta->subs[clamped_sel].has_loudness) {
            dsp->SetLoudness(meta->subs[clamped_sel].loudness);
        } else if (!dsp->HasLoudness()) {
            apply_json_metadata(*dsp, top_meta);
        }
        return dsp;
    }

    if (arch == "WaveNet" && j.contains("config") && j["config"].is_object()) {
        int a2_ch = 0;
        if (nam::wavenet::a2_fast::is_a2_shape(j["config"], &a2_ch)) {
            nam::verify_config_version(top_meta.version);
            const double sr = top_meta.sample_rate > 0.0 ? top_meta.sample_rate : 48000.0;
#ifdef CONFIG_ESP_NAM_P4_PIE
            if (a2_ch == 8) {
                std::vector<float> weights = j.at("weights").get<std::vector<float>>();
                auto dsp = instantiate_p4_a2_with_cache(std::move(weights), sr, model_path, outcome);
                apply_json_metadata(*dsp, top_meta);
                return dsp;
            }
#else
            (void)model_path;
            (void)outcome;
#endif
            if (a2_ch == 3) {
                std::vector<float> weights = j.at("weights").get<std::vector<float>>();
                set_loading_stage(75, "Prewarming A2 3ch float");
                return nam::create_dsp(nam::wavenet::a2_lite_p4::create_a2_lite_p4_config(sr), std::move(weights),
                                       top_meta);
            }
        }
    }

    set_loading_stage(75, "Constructing NAM Core float DSP");
    nam::dspData data;
    nam::DspLoadOptions opts;
    opts.prewarm = false;
    return nam::get_dsp(j, data, opts);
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

#ifdef CONFIG_ESP_NAM_P4_PIE
static std::unique_ptr<nam::DSP> try_build_namb_p4(const uint8_t *data, size_t size, const ParsedMeta &meta,
                                                   const std::string &model_path, EngineBuildOutcome *outcome)
{
    if (size < 84 || data[80] != nam::namb::ARCH_WAVENET || meta.channels != 8 ||
        meta.weight_count != kA2FullWeightCount) {
        return nullptr;
    }

    uint32_t magic = 0;
    uint32_t weights_offset = 0;
    memcpy(&magic, data, sizeof(magic));
    memcpy(&weights_offset, data + 12, sizeof(weights_offset));
    if (magic != nam::namb::MAGIC || weights_offset + meta.weight_count * sizeof(float) > size) {
        return nullptr;
    }

    /* Extract sample_rate and loudness from the 48-byte NAMB metadata block at offset 32. */
    uint8_t meta_flags = data[36];
    double sr = 48000.0;
    double loudness = 0.0;
    memcpy(&sr, data + 40, sizeof(sr));
    memcpy(&loudness, data + 48, sizeof(loudness));
    if (sr <= 0.0) {
        sr = 48000.0;
    }

    const float *w_ptr = reinterpret_cast<const float *>(data + weights_offset);
    std::vector<float> weights(w_ptr, w_ptr + meta.weight_count);
    auto dsp = instantiate_p4_a2_with_cache(std::move(weights), sr, model_path, outcome);
    if ((meta_flags & nam::namb::META_HAS_LOUDNESS) != 0) {
        dsp->SetLoudness(loudness);
    }
    return dsp;
}
#endif /* CONFIG_ESP_NAM_P4_PIE */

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

static void apply_cleared_state(bool erase_nvs, bool force_bypass, const char *err_msg)
{
    if (audio_task_hold_nam()) {
        audio_task_release_nam(nullptr, 0.0f);
    }
    s_live.reset();
    memset(&s_live_meta, 0, sizeof(s_live_meta));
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

    bool is_namb = false;
    if (!valid_model_filename(name, &is_namb)) {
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
    ParsedMeta meta = {};
    EngineBuildOutcome outcome = {};
    std::unique_ptr<nam::DSP> next;

    try {
        if (is_namb) {
            std::vector<uint8_t> raw = read_binary_file(path);
            inspect_namb_bytes(raw.data(), raw.size(), &meta);
            worker_yield();
#ifdef CONFIG_ESP_NAM_P4_PIE
            next = try_build_namb_p4(raw.data(), raw.size(), meta, path_str, &outcome);
#endif
            if (!next) {
                next = nam::get_dsp_namb(raw.data(), raw.size());
            }
        } else {
            {
                nlohmann::json j = nam::validate_nam_file(std::filesystem::path(path));
                inspect_nam_json(j, &meta);
                worker_yield();
                next = build_nam_dsp_from_json(j, path_str, slim_val, &meta, &outcome);
            }
            worker_yield();
        }

        if (!next) {
            throw std::runtime_error("Factory returned null DSP");
        }
        if (!next->HasLoudness() && meta.has_fallback_loudness) {
            next->SetLoudness(meta.fallback_loudness);
        }

        set_loading_stage(95, "Finalizing audio buffers");
        if (outcome.is_p4_pie) {
            /* NamP4A2Model already applied its exact calibrated/cached prewarm state. */
            next->SetPrewarmOnReset(false);
            next->Reset(static_cast<double>(BOARD_AUDIO_SAMPLE_RATE_HZ), BOARD_AUDIO_BLOCK_FRAMES);
        } else {
            nam_amp_prepare(*next, static_cast<double>(BOARD_AUDIO_SAMPLE_RATE_HZ), BOARD_AUDIO_BLOCK_FRAMES,
                            worker_yield);
        }
    } catch (const std::exception &err) {
        ESP_LOGE(TAG, "load %s failed: %s", name, err.what());
        apply_cleared_state(true, true, err.what());
        return;
    }

    const int64_t t1 = esp_timer_get_time();
    const float load_ms = static_cast<float>((t1 - t0) / 1000.0);
    const bool has_loud = next->HasLoudness();
    const float loud_db = has_loud ? static_cast<float>(next->GetLoudness()) : 0.0f;
    const float norm_gain_db = nam_amp_output_gain_db(*next);
    const double sr_hz = next->GetExpectedSampleRate();

    if (!audio_task_hold_nam()) {
        ESP_LOGW(TAG, "audio hold timed out publishing %s", name);
        return;
    }
    s_live = std::move(next);
    s_live_meta = meta;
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
    s_info.is_p4_pie = outcome.is_p4_pie;
    s_info.from_p4cache = outcome.from_p4cache;
    snprintf(s_info.name, sizeof(s_info.name), "%s", name);
    s_info.pending_name[0] = '\0';
    snprintf(s_info.architecture, sizeof(s_info.architecture), "%s", meta.architecture);
    snprintf(s_info.engine, sizeof(s_info.engine), "%s", outcome.is_p4_pie ? "NAM-P4 PIE" : "NAM Core Float");
    s_info.channels = meta.channels;
    s_info.submodel_count = meta.submodel_count;
    s_info.weight_count = meta.weight_count;
    s_info.sample_rate_hz = sr_hz;
    s_info.loudness_db = loud_db;
    s_info.output_gain_db = norm_gain_db;
    s_info.slim_value = slim_val;
    s_info.rms_error = outcome.rms_error;
    s_info.load_ms = load_ms;
    s_info.heap_internal_free = free_int;
    s_info.heap_spiram_free = free_psram;
    xSemaphoreGive(s_state_lock);

    if (outcome.is_p4_pie) {
        ESP_LOGI(TAG,
                 "live \"%s\" | engine NAM-P4 PIE (%s) | rms_error %.6f | ch %d | loudness %.2f dB | norm_gain %.2f dB "
                 "| %.1f ms | heap internal %u spiram %u",
                 name, outcome.from_p4cache ? ".p4cache" : "calibrated", outcome.rms_error, meta.channels, loud_db,
                 norm_gain_db, load_ms, static_cast<unsigned>(free_int), static_cast<unsigned>(free_psram));
    } else {
        ESP_LOGI(TAG,
                 "live \"%s\" | engine NAM Core Float | arch %s | ch %d (slim %.2f) | loudness %.2f dB | norm_gain "
                 "%.2f dB | %.1f ms | heap internal %u spiram %u",
                 name, meta.architecture, meta.channels, slim_val, loud_db, norm_gain_db, load_ms,
                 static_cast<unsigned>(free_int), static_cast<unsigned>(free_psram));
    }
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
        if (!valid_model_filename(entry->d_name, nullptr)) {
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

static void model_worker_task(void *arg)
{
    (void)arg;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        while (true) {
            ReqKind kind = ReqKind::None;
            char target[MODEL_STORE_NAME_MAX + 1] = "";
            int delta = 0;
            float slim_val = 1.0f;
            uint32_t seq = 0;

            xSemaphoreTake(s_state_lock, portMAX_DELAY);
            kind = s_req_kind;
            snprintf(target, sizeof(target), "%s", s_req_name);
            delta = s_req_delta;
            slim_val = s_slim_target;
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
            } else if (kind == ReqKind::SetSlim) {
                perform_set_slim(slim_val);
            }

            xSemaphoreTake(s_state_lock, portMAX_DELAY);
            if (seq > s_done_seq) {
                s_done_seq = seq;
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
    nam::namb_init();

#ifdef CONFIG_ESP_NAM_P4_PIE
    int max_diff = 0;
    const bool pie_ok = nam_p4_self_test(&max_diff);
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_info.pie_self_test_ok = pie_ok;
    s_info.pie_self_test_diff = max_diff;
    xSemaphoreGive(s_state_lock);

    if (pie_ok) {
        ESP_LOGI(TAG, "nam_p4 Xesppie self-test PASS (max_lsb_diff=%d)", max_diff);
    } else {
        ESP_LOGE(TAG, "nam_p4 Xesppie self-test FAIL (max_lsb_diff=%d)", max_diff);
    }
#endif

    if (s_worker_task == nullptr) {
#if CONFIG_SPIRAM
        const uint32_t stack_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
        if (xTaskCreatePinnedToCoreWithCaps(model_worker_task, "model_worker", 16384, nullptr, 3, &s_worker_task, 0,
                                            stack_caps) != pdPASS) {
            xTaskCreatePinnedToCore(model_worker_task, "model_worker", 16384, nullptr, 3, &s_worker_task, 0);
        }
#else
        xTaskCreatePinnedToCore(model_worker_task, "model_worker", 16384, nullptr, 3, &s_worker_task, 0);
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
                 clamped < 0.5f ? "3ch LITE" : "8ch FULL PIE");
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
    if (info.is_p4_pie) {
        printf("  p4cache %d | rms_error %.6f\n", info.from_p4cache ? 1 : 0, info.rms_error);
    }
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
