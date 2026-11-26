#include "namb_s3_loader.h"

#include "esp_heap_caps.h"
#include "esp_rom_crc.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace
{

/* Tone3000 writes the four bytes 'B','M','A','N'. On a little-endian load that word is 0x4E414D42. */
constexpr uint32_t kToneMagic = 0x4E414D42u;
constexpr uint16_t kToneVersion = 1;
constexpr uint8_t kArchWavenet = 3;
constexpr uint8_t kMetaHasLoudness = 0x01;
constexpr uint8_t kActivationLeakyRelu = 4;
constexpr size_t kToneHeader = 32;
constexpr size_t kToneMetadata = 48;
constexpr size_t kToneModel = kToneHeader + kToneMetadata;
constexpr size_t kChannels = 8;
constexpr size_t kLayers = 23;
constexpr size_t kHeadKernel = 16;
constexpr size_t kWeightCount = 12146;
constexpr size_t kFileSize = 32 + kWeightCount * sizeof(float);
constexpr size_t kPreparedFileSize = 49748;
constexpr uint16_t kCoyopedalArch = 2;
constexpr uint32_t kSampleRate = 48000;
constexpr float kLeakySlope = 0.01f;

constexpr int kKernels[kLayers] = {6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 15, 15, 6, 6, 6, 6, 6, 6, 6};
constexpr int kDilations[kLayers] = {
    1, 3, 7, 17, 41, 101, 239, 1, 3, 7, 17, 41, 101, 239, 1, 13, 1, 3, 7, 17, 41, 101, 239};

void set_error(char *error, size_t capacity, const char *message)
{
    if (error == nullptr || capacity == 0) {
        return;
    }
    std::snprintf(error, capacity, "%s", message);
}

uint32_t read_u32(const uint8_t *data)
{
    uint32_t value = 0;
    std::memcpy(&value, data, sizeof(value));
    return value;
}

uint16_t read_u16(const uint8_t *data)
{
    uint16_t value = 0;
    std::memcpy(&value, data, sizeof(value));
    return value;
}

/* Tone3000 checksum covers every byte except the checksum field at offset 24. */
uint32_t tone_file_crc(const uint8_t *data, size_t size)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < size; i++) {
        if (i >= 24 && i < 28) {
            continue;
        }
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 1u) != 0u ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

struct Reader {
    const uint8_t *cursor;
    const uint8_t *end;
    bool ok;

    bool need(size_t count)
    {
        if (!ok || cursor + count > end) {
            ok = false;
            return false;
        }
        return true;
    }

    uint8_t u8()
    {
        if (!need(1)) {
            return 0;
        }
        return *cursor++;
    }

    uint16_t u16()
    {
        if (!need(2)) {
            return 0;
        }
        const uint16_t value = read_u16(cursor);
        cursor += 2;
        return value;
    }

    uint32_t u32()
    {
        if (!need(4)) {
            return 0;
        }
        const uint32_t value = read_u32(cursor);
        cursor += 4;
        return value;
    }

    int32_t i32()
    {
        return static_cast<int32_t>(u32());
    }

    float f32()
    {
        const uint32_t bits = u32();
        float value = 0.0f;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }

    double f64()
    {
        if (!need(8)) {
            return 0.0;
        }
        double value = 0.0;
        std::memcpy(&value, cursor, sizeof(value));
        cursor += 8;
        return value;
    }

    void skip(size_t count)
    {
        if (need(count)) {
            cursor += count;
        }
    }
};

bool skip_activation(Reader &reader, bool require_leaky)
{
    const uint8_t type = reader.u8();
    const uint8_t params = reader.u8();
    if (!reader.ok) {
        return false;
    }
    if (!require_leaky) {
        reader.skip(static_cast<size_t>(params) * sizeof(float));
        return reader.ok;
    }
    if (type != kActivationLeakyRelu || params < 1) {
        return false;
    }
    const float slope = reader.f32();
    if (!reader.ok || std::fabs(slope - kLeakySlope) > 1.0e-6f) {
        return false;
    }
    reader.skip(static_cast<size_t>(params - 1) * sizeof(float));
    return reader.ok;
}

bool film_inactive(Reader &reader)
{
    const uint8_t flags = reader.u8();
    reader.u8();
    reader.u16();
    return reader.ok && (flags & 0x01u) == 0;
}

bool is_coyopedal(const uint8_t *data, size_t size)
{
    if (data == nullptr || (size != kFileSize && size != kPreparedFileSize)) {
        return false;
    }
    if (std::memcmp(data, "NAMB", 4) != 0 || read_u16(data + 4) != kToneVersion) {
        return false;
    }
    return read_u16(data + 6) == kCoyopedalArch && read_u32(data + 8) == kSampleRate &&
           read_u32(data + 12) == kWeightCount;
}

bool write_header(uint8_t *out, const float *weights)
{
    std::memset(out, 0, kFileSize);
    std::memcpy(out, "NAMB", 4);
    const uint16_t version = kToneVersion;
    const uint16_t arch = kCoyopedalArch;
    const uint32_t rate = kSampleRate;
    const uint32_t count = kWeightCount;
    const uint32_t offset = 32;
    std::memcpy(out + 4, &version, sizeof(version));
    std::memcpy(out + 6, &arch, sizeof(arch));
    std::memcpy(out + 8, &rate, sizeof(rate));
    std::memcpy(out + 12, &count, sizeof(count));
    std::memcpy(out + 32, weights, kWeightCount * sizeof(float));
    const uint32_t crc = esp_rom_crc32_le(0, out + 32, kWeightCount * sizeof(float));
    std::memcpy(out + 16, &crc, sizeof(crc));
    std::memcpy(out + 20, &offset, sizeof(offset));
    return true;
}

struct WeightCursor {
    const uint8_t *cursor;
    const uint8_t *end;
    bool ok;

    float take()
    {
        if (!ok || cursor + sizeof(float) > end) {
            ok = false;
            return 0.0f;
        }
        float value = 0.0f;
        std::memcpy(&value, cursor, sizeof(value));
        cursor += sizeof(float);
        if (!std::isfinite(value)) {
            ok = false;
            return 0.0f;
        }
        return value;
    }
};

bool expand_a2(const uint8_t *src, size_t src_count, int channels, float *dst)
{
    std::memset(dst, 0, kWeightCount * sizeof(float));
    WeightCursor cursor{src, src + src_count * sizeof(float), true};
    for (int channel = 0; channel < channels; channel++) {
        dst[channel] = cursor.take();
    }
    size_t at = kChannels;
    for (size_t layer = 0; layer < kLayers; layer++) {
        const int kernel = kKernels[layer];
        for (int out = 0; out < channels; out++) {
            for (int in = 0; in < channels; in++) {
                for (int tap = 0; tap < kernel; tap++) {
                    dst[at + static_cast<size_t>(tap) * kChannels * kChannels + static_cast<size_t>(in) * kChannels +
                        static_cast<size_t>(out)] = cursor.take();
                }
            }
        }
        at += static_cast<size_t>(kernel) * kChannels * kChannels;
        for (int channel = 0; channel < channels; channel++) {
            dst[at + static_cast<size_t>(channel)] = cursor.take();
        }
        at += kChannels;
        for (int channel = 0; channel < channels; channel++) {
            dst[at + static_cast<size_t>(channel)] = cursor.take();
        }
        at += kChannels;
        for (int out = 0; out < channels; out++) {
            for (int in = 0; in < channels; in++) {
                dst[at + static_cast<size_t>(in) * kChannels + static_cast<size_t>(out)] = cursor.take();
            }
        }
        at += kChannels * kChannels;
        for (int channel = 0; channel < channels; channel++) {
            dst[at + static_cast<size_t>(channel)] = cursor.take();
        }
        at += kChannels;
    }
    for (int in = 0; in < channels; in++) {
        for (size_t tap = 0; tap < kHeadKernel; tap++) {
            dst[at + tap * kChannels + static_cast<size_t>(in)] = cursor.take();
        }
    }
    at += kHeadKernel * kChannels;
    dst[at++] = cursor.take();
    dst[at++] = cursor.take();
    return cursor.ok && cursor.cursor == cursor.end && at == kWeightCount;
}

int convert_tone3000(const uint8_t *data, size_t size, namb_s3_image *image, char *error, size_t error_capacity)
{
    if (size < kToneModel) {
        set_error(error, error_capacity, "NAMB file too small");
        return NAMB_S3_ERROR;
    }
    if (read_u32(data) != kToneMagic || read_u16(data + 4) != kToneVersion) {
        set_error(error, error_capacity, "invalid .namb header");
        return NAMB_S3_ERROR;
    }
    const uint32_t total_size = read_u32(data + 8);
    const uint32_t weights_offset = read_u32(data + 12);
    const uint32_t weight_count = read_u32(data + 16);
    const uint32_t stored_crc = read_u32(data + 24);
    if (total_size > size || weights_offset < kToneModel ||
        weights_offset + static_cast<uint64_t>(weight_count) * sizeof(float) > total_size) {
        set_error(error, error_capacity, "NAMB weights out of range");
        return NAMB_S3_ERROR;
    }
    if (tone_file_crc(data, total_size) != stored_crc) {
        set_error(error, error_capacity, "NAMB checksum mismatch");
        return NAMB_S3_ERROR;
    }

    Reader meta{data + kToneHeader, data + kToneModel, true};
    meta.u8();
    meta.u8();
    meta.u8();
    const uint8_t meta_flags = meta.u8();
    const double sample_rate = meta.f64();
    const double loudness = meta.f64();
    if (!meta.ok) {
        set_error(error, error_capacity, "NAMB metadata truncated");
        return NAMB_S3_ERROR;
    }

    Reader model{data + kToneModel, data + weights_offset, true};
    const uint8_t arch = model.u8();
    model.u8();
    model.u16();
    if (!model.ok) {
        set_error(error, error_capacity, "NAMB model block truncated");
        return NAMB_S3_ERROR;
    }
    if (arch != kArchWavenet) {
        return NAMB_S3_NOT_A2;
    }
    const uint8_t in_channels = model.u8();
    const uint8_t has_head = model.u8();
    const uint8_t layer_arrays = model.u8();
    const uint8_t has_condition = model.u8();
    if (!model.ok || in_channels != 1 || has_head != 0 || layer_arrays != 1 || has_condition != 0) {
        return NAMB_S3_NOT_A2;
    }

    const uint16_t input_size = model.u16();
    const uint16_t condition_size = model.u16();
    const uint16_t head_size = model.u16();
    const uint16_t channels = model.u16();
    const uint16_t bottleneck = model.u16();
    const uint16_t head_kernel = model.u16();
    const uint8_t head_bias = model.u8();
    const uint8_t num_dilations = model.u8();
    const uint16_t groups_input = model.u16();
    const uint16_t groups_mixin = model.u16();
    const uint8_t layer1x1_active = model.u8();
    const uint16_t layer1x1_groups = model.u16();
    model.u8();
    const uint8_t head1x1_active = model.u8();
    model.u16();
    model.u16();
    model.u8();
    if (!model.ok) {
        set_error(error, error_capacity, "NAMB layer array truncated");
        return NAMB_S3_ERROR;
    }
    bool film_ok = true;
    for (int film = 0; film < 8; film++) {
        film_ok = film_inactive(model) && film_ok;
    }
    if (!film_ok || input_size != 1 || condition_size != 1 || head_size != 1 || channels != bottleneck ||
        (channels != 3 && channels != 8) || head_kernel != kHeadKernel || head_bias == 0 || num_dilations != kLayers ||
        groups_input != 1 || groups_mixin != 1 || layer1x1_active == 0 || layer1x1_groups != 1 || head1x1_active != 0) {
        return NAMB_S3_NOT_A2;
    }
    if (std::fabs(sample_rate - static_cast<double>(kSampleRate)) > 0.5) {
        set_error(error, error_capacity, "A2 model sample rate is not 48000");
        return NAMB_S3_ERROR;
    }
    for (size_t layer = 0; layer < kLayers; layer++) {
        if (model.i32() != kDilations[layer]) {
            return NAMB_S3_NOT_A2;
        }
    }
    for (size_t layer = 0; layer < kLayers; layer++) {
        if (model.u16() != static_cast<uint16_t>(kKernels[layer])) {
            return NAMB_S3_NOT_A2;
        }
    }
    for (size_t layer = 0; layer < kLayers; layer++) {
        if (!skip_activation(model, true)) {
            return model.ok ? NAMB_S3_NOT_A2 : NAMB_S3_ERROR;
        }
    }
    for (size_t layer = 0; layer < kLayers; layer++) {
        if (model.u8() != 0) {
            return NAMB_S3_NOT_A2;
        }
    }
    for (size_t layer = 0; layer < kLayers; layer++) {
        if (!skip_activation(model, false)) {
            set_error(error, error_capacity, "NAMB activation truncated");
            return NAMB_S3_ERROR;
        }
    }
    if (!model.ok) {
        set_error(error, error_capacity, "NAMB model block truncated");
        return NAMB_S3_ERROR;
    }

    const size_t expect = channels == 8 ? kWeightCount : 1871;
    if (weight_count != expect) {
        set_error(error, error_capacity, "A2 weight count mismatch");
        return NAMB_S3_ERROR;
    }

    float *weights = static_cast<float *>(heap_caps_malloc(kWeightCount * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    uint8_t *out = static_cast<uint8_t *>(heap_caps_malloc(kFileSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (weights == nullptr || out == nullptr) {
        heap_caps_free(weights);
        heap_caps_free(out);
        set_error(error, error_capacity, "PSRAM allocation failed");
        return NAMB_S3_ERROR;
    }
    const bool expanded = expand_a2(data + weights_offset, weight_count, channels, weights);
    if (!expanded) {
        heap_caps_free(weights);
        heap_caps_free(out);
        set_error(error, error_capacity, "A2 weight stream invalid");
        return NAMB_S3_ERROR;
    }
    write_header(out, weights);
    heap_caps_free(weights);
    image->data = out;
    image->size = kFileSize;
    image->has_loudness = (meta_flags & kMetaHasLoudness) != 0 ? 1 : 0;
    image->loudness_db = image->has_loudness != 0 ? static_cast<float>(loudness) : 0.0f;
    image->prepared = 0;
    set_error(error, error_capacity, "");
    return NAMB_S3_OK;
}

} // namespace

extern "C" int namb_s3_convert(const uint8_t *data, size_t size, namb_s3_image *image, char *error,
                               size_t error_capacity)
{
    if (image == nullptr) {
        set_error(error, error_capacity, "missing image");
        return NAMB_S3_ERROR;
    }
    *image = {};
    if (data == nullptr || size < 8) {
        set_error(error, error_capacity, "invalid .namb header");
        return NAMB_S3_ERROR;
    }
    if (is_coyopedal(data, size)) {
        const uint32_t stored = read_u32(data + 16);
        const uint32_t actual = esp_rom_crc32_le(0, data + 32, kWeightCount * sizeof(float));
        if (stored != actual) {
            set_error(error, error_capacity, "CoyoPedal .namb checksum mismatch");
            return NAMB_S3_ERROR;
        }
        uint8_t *out = static_cast<uint8_t *>(heap_caps_malloc(kFileSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (out == nullptr) {
            set_error(error, error_capacity, "PSRAM allocation failed");
            return NAMB_S3_ERROR;
        }
        std::memcpy(out, data, kFileSize);
        image->data = out;
        image->size = kFileSize;
        image->prepared = size == kPreparedFileSize ? 1 : 0;
        set_error(error, error_capacity, "");
        return NAMB_S3_OK;
    }
    return convert_tone3000(data, size, image, error, error_capacity);
}
