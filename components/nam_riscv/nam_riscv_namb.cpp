#include "nam_riscv_internal.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace nam_riscv_detail {

namespace {

constexpr uint32_t kNambMagic = 0x4E414D42u; /* "NAMB" */
constexpr uint16_t kNambFormatVersion = 1u;
constexpr size_t kNambHeaderSize = 32u;
constexpr size_t kNambMetaSize = 48u;
constexpr size_t kNambModelOffset = kNambHeaderSize + kNambMetaSize; /* 80 */

constexpr uint8_t kArchWaveNet = 3u;
constexpr uint8_t kMetaHasLoudness = 0x01u;
constexpr uint8_t kMetaHasInputLevel = 0x02u;
constexpr uint8_t kMetaHasOutputLevel = 0x04u;

constexpr uint8_t kActLeakyReLU = 3u; /* Matches nam::activations::ActivationType::LeakyReLU */
constexpr uint8_t kGatingNone = 0u;

static uint32_t compute_namb_file_crc32(const uint8_t *data, size_t size)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < size; ++i) {
        if (i >= 24u && i < 28u) {
            continue;
        }
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

struct ByteReader {
    const uint8_t *data = nullptr;
    size_t size = 0;
    size_t pos = 0;
    bool ok = true;

    bool need(size_t n)
    {
        if (!ok || pos + n > size) {
            ok = false;
            return false;
        }
        return true;
    }

    uint8_t u8()
    {
        return need(1) ? data[pos++] : 0u;
    }

    uint16_t u16()
    {
        if (!need(2)) {
            return 0u;
        }
        uint16_t v = 0;
        std::memcpy(&v, data + pos, 2);
        pos += 2;
        return v;
    }

    uint32_t u32()
    {
        if (!need(4)) {
            return 0u;
        }
        uint32_t v = 0;
        std::memcpy(&v, data + pos, 4);
        pos += 4;
        return v;
    }

    int32_t i32()
    {
        if (!need(4)) {
            return 0;
        }
        int32_t v = 0;
        std::memcpy(&v, data + pos, 4);
        pos += 4;
        return v;
    }

    float f32()
    {
        if (!need(4)) {
            return 0.0f;
        }
        float v = 0.0f;
        std::memcpy(&v, data + pos, 4);
        pos += 4;
        return v;
    }

    double f64()
    {
        if (!need(8)) {
            return 0.0;
        }
        double v = 0.0;
        std::memcpy(&v, data + pos, 8);
        pos += 8;
        return v;
    }

    void skip(size_t n)
    {
        if (need(n)) {
            pos += n;
        }
    }
};

static bool check_namb_film_inactive(ByteReader &r)
{
    const uint8_t flags = r.u8();
    (void)r.u8();
    (void)r.u16();
    return r.ok && ((flags & 0x01u) == 0u);
}

static bool check_namb_activation(ByteReader &r, bool require_leaky_001)
{
    const uint8_t type = r.u8();
    const uint8_t pcount = r.u8();
    if (!r.ok) {
        return false;
    }
    float first_param = kLeakySlope;
    for (uint8_t i = 0; i < pcount; ++i) {
        const float v = r.f32();
        if (i == 0) {
            first_param = v;
        }
    }
    if (!r.ok) {
        return false;
    }
    if (!require_leaky_001) {
        return true;
    }
    return type == kActLeakyReLU && std::fabs(first_param - kLeakySlope) <= 1e-6f;
}

} // namespace

esp_err_t parse_namb_buffer(const uint8_t *data, size_t size, bool load_weights, std::vector<float> *out_weights,
                            nam_riscv_meta_t *out_meta, char *err_buf, size_t err_len)
{
    if (data == nullptr || size < kNambModelOffset + 4u || out_meta == nullptr) {
        write_err(err_buf, err_len, "Truncated or invalid .namb file");
        return ESP_FAIL;
    }
    std::memset(out_meta, 0, sizeof(*out_meta));

    ByteReader r{data, size, 0, true};
    const uint32_t magic = r.u32();
    const uint16_t fmt_ver = r.u16();
    (void)r.u16(); /* flags */
    (void)r.u32(); /* model_offset */
    const uint32_t weights_offset = r.u32();
    const uint32_t weight_count = r.u32();
    (void)r.u32(); /* reserved */
    const uint32_t file_crc = r.u32();
    (void)r.u32(); /* reserved */

    if (!r.ok || magic != kNambMagic || fmt_ver != kNambFormatVersion) {
        write_err(err_buf, err_len, "Invalid .namb header or unsupported format version");
        return ESP_FAIL;
    }
    if (file_crc != 0u && compute_namb_file_crc32(data, size) != file_crc) {
        write_err(err_buf, err_len, ".namb CRC32 checksum mismatch");
        return ESP_FAIL;
    }
    if (weights_offset > size || static_cast<uint64_t>(weights_offset) + static_cast<uint64_t>(weight_count) * 4ull > size) {
        write_err(err_buf, err_len, ".namb weights slice exceeds file size");
        return ESP_FAIL;
    }

    /* 48-byte metadata block at offset 32. */
    (void)r.u8(); /* ver_major */
    (void)r.u8(); /* ver_minor */
    (void)r.u8(); /* ver_patch */
    const uint8_t meta_flags = r.u8();
    const double sr = r.f64();
    const double loudness = r.f64();
    const double in_lvl = r.f64();
    const double out_lvl = r.f64();
    r.skip(12);

    /* Model descriptor at offset 80. */
    const uint8_t arch = r.u8();
    (void)r.u8();
    (void)r.u16();
    if (!r.ok) {
        write_err(err_buf, err_len, "Truncated .namb model descriptor");
        return ESP_FAIL;
    }
    if (arch != kArchWaveNet) {
        write_err(err_buf, err_len, "Unsupported .namb arch=%u (WaveNet A2 3ch/8ch only)", static_cast<unsigned>(arch));
        return ESP_ERR_NOT_SUPPORTED;
    }

    const uint8_t in_channels = r.u8();
    const uint8_t has_head = r.u8();
    const uint8_t num_layer_arrays = r.u8();
    const uint8_t has_cond_dsp = r.u8();
    if (!r.ok || in_channels != 1u || has_head != 0u || num_layer_arrays != 1u || has_cond_dsp != 0u) {
        write_err(err_buf, err_len, "Unsupported non-A2 .namb WaveNet header");
        return ESP_ERR_NOT_SUPPORTED;
    }

    const uint16_t input_size = r.u16();
    const uint16_t condition_size = r.u16();
    const uint16_t head_size = r.u16();
    const uint16_t la_channels = r.u16();
    const uint16_t bottleneck = r.u16();
    const uint16_t head_k_raw = r.u16();
    const int head_k = (head_k_raw == 0u) ? 1 : static_cast<int>(head_k_raw);
    const bool head_bias = (r.u8() != 0u);
    const uint8_t num_dilations = r.u8();
    const uint16_t groups_input = r.u16();
    const uint16_t groups_mixin = r.u16();

    const bool l1x1_active = (r.u8() != 0u);
    const uint16_t l1x1_groups = r.u16();
    (void)r.u8();

    const bool h1x1_active = (r.u8() != 0u);
    (void)r.u16();
    (void)r.u16();
    (void)r.u8();

    bool films_ok = true;
    for (int f = 0; f < 8; ++f) {
        if (!check_namb_film_inactive(r)) {
            films_ok = false;
        }
    }

    if (!r.ok || !films_ok || input_size != 1u || condition_size != 1u || head_size != 1u ||
        la_channels != bottleneck ||
        (la_channels != NAM_RISCV_CHANNELS_LITE && la_channels != NAM_RISCV_CHANNELS_FULL) ||
        head_k != kHeadKernelSize || !head_bias || num_dilations != kNumLayers || groups_input != 1u ||
        groups_mixin != 1u || !l1x1_active || l1x1_groups != 1u || h1x1_active) {
        write_err(err_buf, err_len, "Unsupported non-A2 .namb WaveNet layer array");
        return ESP_ERR_NOT_SUPPORTED;
    }

    for (int i = 0; i < kNumLayers; ++i) {
        if (r.i32() != kDilations[i]) {
            write_err(err_buf, err_len, ".namb dilations mismatch A2 topology");
            return ESP_ERR_NOT_SUPPORTED;
        }
    }
    for (int i = 0; i < kNumLayers; ++i) {
        if (static_cast<int>(r.u16()) != kKernelSizes[i]) {
            write_err(err_buf, err_len, ".namb kernel_sizes mismatch A2 topology");
            return ESP_ERR_NOT_SUPPORTED;
        }
    }
    for (int i = 0; i < kNumLayers; ++i) {
        if (!check_namb_activation(r, true)) {
            write_err(err_buf, err_len, ".namb activations must be LeakyReLU(0.01)");
            return ESP_ERR_NOT_SUPPORTED;
        }
    }
    for (int i = 0; i < kNumLayers; ++i) {
        if (r.u8() != kGatingNone) {
            write_err(err_buf, err_len, ".namb gated WaveNet is not A2");
            return ESP_ERR_NOT_SUPPORTED;
        }
    }
    for (int i = 0; i < kNumLayers; ++i) {
        if (!check_namb_activation(r, false)) {
            write_err(err_buf, err_len, "Truncated .namb secondary activations");
            return ESP_FAIL;
        }
    }

    const int ch = static_cast<int>(la_channels);
    const uint32_t expected_w = expected_a2_weight_count(ch);
    if (!r.ok || weight_count != expected_w) {
        write_err(err_buf, err_len, ".namb weight count %u != expected %u", static_cast<unsigned>(weight_count),
                  static_cast<unsigned>(expected_w));
        return ESP_FAIL;
    }

    if (load_weights && out_weights != nullptr) {
        out_weights->resize(weight_count);
        std::memcpy(out_weights->data(), data + weights_offset, static_cast<size_t>(weight_count) * sizeof(float));
    }

    std::snprintf(out_meta->architecture, sizeof(out_meta->architecture), "WaveNet(.namb)");
    out_meta->channels = ch;
    out_meta->submodel_count = 1;
    out_meta->weight_count = weight_count;
    out_meta->total_file_weights = weight_count;
    out_meta->sample_rate_hz = (sr > 0.0) ? sr : 48000.0;
    out_meta->is_slimmable = false;
    out_meta->has_loudness = (meta_flags & kMetaHasLoudness) != 0u;
    out_meta->loudness_db = out_meta->has_loudness ? loudness : 0.0;
    out_meta->has_input_level = (meta_flags & kMetaHasInputLevel) != 0u;
    out_meta->input_level_dbu = out_meta->has_input_level ? in_lvl : 0.0;
    out_meta->has_output_level = (meta_flags & kMetaHasOutputLevel) != 0u;
    out_meta->output_level_dbu = out_meta->has_output_level ? out_lvl : 0.0;
    return ESP_OK;
}

} // namespace nam_riscv_detail
