#include "wav_pcm.h"

#include <cstring>

namespace {

bool read_u16(const uint8_t *data, uint16_t *out)
{
    memcpy(out, data, 2);
    return true;
}

bool read_u32(const uint8_t *data, uint32_t *out)
{
    memcpy(out, data, 4);
    return true;
}

float sample_from_i24(const uint8_t *bytes)
{
    int value = bytes[0] | (bytes[1] << 8) | (bytes[2] << 16);
    if (value & (1 << 23)) {
        value |= ~((1 << 24) - 1);
    }
    return static_cast<float>(value) * (1.0f / static_cast<float>(1 << 23));
}

} // namespace

bool wav_pcm_load(const uint8_t *data, size_t length, std::vector<float> *samples, int *sample_rate)
{
    if (data == nullptr || samples == nullptr || sample_rate == nullptr || length < 12) {
        return false;
    }
    if (memcmp(data, "RIFF", 4) != 0 || memcmp(data + 8, "WAVE", 4) != 0) {
        return false;
    }

    uint16_t audio_format = 0;
    uint16_t channels = 0;
    uint32_t rate = 0;
    uint16_t bits = 0;
    const uint8_t *pcm = nullptr;
    uint32_t pcm_bytes = 0;
    size_t offset = 12;
    while (offset + 8 <= length) {
        const uint8_t *id = data + offset;
        uint32_t size = 0;
        read_u32(data + offset + 4, &size);
        offset += 8;
        if (offset + size > length) {
            return false;
        }
        if (memcmp(id, "fmt ", 4) == 0) {
            if (size < 16) {
                return false;
            }
            read_u16(data + offset, &audio_format);
            read_u16(data + offset + 2, &channels);
            read_u32(data + offset + 4, &rate);
            read_u16(data + offset + 14, &bits);
        } else if (memcmp(id, "data", 4) == 0) {
            pcm = data + offset;
            pcm_bytes = size;
        }
        offset += size + (size & 1);
    }
    if (pcm == nullptr || channels != 1 || rate == 0) {
        return false;
    }

    if (audio_format == 1 && bits == 16) {
        if (pcm_bytes % 2 != 0) {
            return false;
        }
        const size_t count = pcm_bytes / 2;
        samples->resize(count);
        const float scale = 1.0f / static_cast<float>(1 << 15);
        for (size_t i = 0; i < count; i++) {
            int16_t value = 0;
            memcpy(&value, pcm + i * 2, 2);
            (*samples)[i] = scale * static_cast<float>(value);
        }
    } else if (audio_format == 1 && bits == 24) {
        if (pcm_bytes % 3 != 0) {
            return false;
        }
        const size_t count = pcm_bytes / 3;
        samples->resize(count);
        for (size_t i = 0; i < count; i++) {
            (*samples)[i] = sample_from_i24(pcm + i * 3);
        }
    } else if (audio_format == 3 && bits == 32) {
        if (pcm_bytes % 4 != 0) {
            return false;
        }
        const size_t count = pcm_bytes / 4;
        samples->resize(count);
        memcpy(samples->data(), pcm, count * sizeof(float));
    } else {
        return false;
    }

    *sample_rate = static_cast<int>(rate);
    return true;
}
