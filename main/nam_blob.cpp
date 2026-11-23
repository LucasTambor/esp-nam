#include "nam_blob.h"

#include <cstring>
#include <stdexcept>
#include <string>

namespace {

struct Reader {
    const uint8_t *data;
    size_t length;
    size_t offset;
};

bool take(Reader *reader, size_t count, const uint8_t **out)
{
    if (count > reader->length - reader->offset) {
        return false;
    }
    *out = reader->data + reader->offset;
    reader->offset += count;
    return true;
}

bool take_u32(Reader *reader, uint32_t *out)
{
    const uint8_t *bytes = nullptr;
    if (!take(reader, 4, &bytes)) {
        return false;
    }
    uint32_t value = 0;
    memcpy(&value, bytes, 4);
    *out = value;
    return true;
}

void restore_weights(nlohmann::json &node, const std::vector<float> &weights)
{
    if (node.is_object()) {
        for (auto &item : node.items()) {
            if (item.key() != "weights") {
                restore_weights(item.value(), weights);
            }
        }
        if (node.contains("weights") && node["weights"].is_object() && node["weights"].contains("enam")) {
            const auto spec = node["weights"]["enam"];
            const uint32_t offset = spec.at(0).get<uint32_t>();
            const uint32_t count = spec.at(1).get<uint32_t>();
            if (static_cast<uint64_t>(offset) + count > weights.size()) {
                throw std::runtime_error("weight offset past the blob table");
            }
            nlohmann::json array = nlohmann::json::array();
            for (uint32_t i = 0; i < count; i++) {
                array.push_back(weights[offset + i]);
            }
            node["weights"] = std::move(array);
        }
    } else if (node.is_array()) {
        for (auto &item : node) {
            restore_weights(item, weights);
        }
    }
}

} // namespace

bool nam_blob_load(const uint8_t *data, size_t length, nam::dspData *out)
{
    if (data == nullptr || out == nullptr) {
        return false;
    }
    Reader reader = {data, length, 0};
    const uint8_t *magic = nullptr;
    if (!take(&reader, 4, &magic) || memcmp(magic, "ENB1", 4) != 0) {
        return false;
    }
    uint32_t version_len = 0;
    uint32_t architecture_len = 0;
    uint32_t config_len = 0;
    uint32_t meta_len = 0;
    uint32_t top_count = 0;
    uint32_t total_count = 0;
    if (!take_u32(&reader, &version_len) || !take_u32(&reader, &architecture_len) ||
        !take_u32(&reader, &config_len) || !take_u32(&reader, &meta_len) || !take_u32(&reader, &top_count) ||
        !take_u32(&reader, &total_count)) {
        return false;
    }
    const uint8_t *rate_bytes = nullptr;
    const uint8_t *version = nullptr;
    const uint8_t *architecture = nullptr;
    const uint8_t *config = nullptr;
    const uint8_t *metadata = nullptr;
    const uint8_t *weight_bytes = nullptr;
    if (!take(&reader, 8, &rate_bytes) || !take(&reader, version_len, &version) ||
        !take(&reader, architecture_len, &architecture) || !take(&reader, config_len, &config) ||
        !take(&reader, meta_len, &metadata) ||
        !take(&reader, static_cast<size_t>(total_count) * sizeof(float), &weight_bytes)) {
        return false;
    }
    if (top_count > total_count) {
        return false;
    }

    double sample_rate = 0.0;
    memcpy(&sample_rate, rate_bytes, sizeof(sample_rate));
    std::vector<float> weights(total_count);
    if (total_count > 0) {
        memcpy(weights.data(), weight_bytes, static_cast<size_t>(total_count) * sizeof(float));
    }

    const char *config_text = reinterpret_cast<const char *>(config);
    const char *meta_text = reinterpret_cast<const char *>(metadata);
    nlohmann::json config_json = nlohmann::json::parse(config_text, config_text + config_len);
    restore_weights(config_json, weights);
    nlohmann::json metadata_json = nlohmann::json::parse(meta_text, meta_text + meta_len);

    out->version.assign(reinterpret_cast<const char *>(version), version_len);
    out->architecture.assign(reinterpret_cast<const char *>(architecture), architecture_len);
    out->config = std::move(config_json);
    out->metadata = std::move(metadata_json);
    out->weights.assign(weights.begin(), weights.begin() + top_count);
    out->expected_sample_rate = sample_rate;
    return true;
}
