#include "cab_ir.h"

#include "dsps_dotprod.h"
#include "esp_ae_rate_cvt.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace {

constexpr size_t kL2MemDmaReserveBytes = 24 * 1024;
constexpr float kPi = 3.14159265358979323846f;
constexpr int kFadeOutTaps = (CAB_IR_MAX_TAPS / 2) < 64 ? (CAB_IR_MAX_TAPS / 2) : 64;

static cab_ir_runner_fn s_parallel_runner = nullptr;

template <typename T>
T *alloc_prefer_l2mem(size_t count, bool *in_sram_out)
{
    const size_t bytes = ((count * sizeof(T)) + 127u) & ~static_cast<size_t>(127u);
    const uint32_t l2_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT;
    T *ptr = nullptr;
    if (heap_caps_get_free_size(l2_caps) >= bytes + kL2MemDmaReserveBytes) {
        ptr = static_cast<T *>(heap_caps_aligned_alloc(128, bytes, l2_caps));
        if (ptr != nullptr) {
            if (in_sram_out != nullptr) {
                *in_sram_out = true;
            }
            std::memset(ptr, 0, bytes);
            return ptr;
        }
    }
#if CONFIG_SPIRAM
    ptr = static_cast<T *>(heap_caps_aligned_alloc(128, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
#else
    ptr = static_cast<T *>(heap_caps_aligned_alloc(128, bytes, MALLOC_CAP_8BIT));
#endif
    if (ptr != nullptr) {
        if (in_sram_out != nullptr) {
            *in_sram_out = false;
        }
        std::memset(ptr, 0, bytes);
    }
    return ptr;
}

static std::vector<float> resample_cubic_fallback(const float *src, size_t src_len, double src_rate, double dst_rate)
{
    const double ratio = dst_rate / src_rate;
    const size_t out_cap = std::min<size_t>(CAB_IR_MAX_TAPS + 64,
                                            static_cast<size_t>(std::max(1.0, std::ceil(src_len * ratio))));
    std::vector<float> out(out_cap, 0.0f);
    auto sample = [src, src_len](long long idx) -> double {
        return (idx < 0 || idx >= static_cast<long long>(src_len)) ? 0.0 : static_cast<double>(src[idx]);
    };
    const double density_comp = src_rate / dst_rate;
    for (size_t i = 0; i < out.size(); ++i) {
        const double pos = (i == 0) ? 0.0 : (static_cast<double>(i) / ratio);
        const long long idx = static_cast<long long>(std::floor(pos));
        const double x = pos - static_cast<double>(idx);
        const double p0 = sample(idx - 1);
        const double p1 = sample(idx);
        const double p2 = sample(idx + 1);
        const double p3 = sample(idx + 2);
        const double val =
            p1 + 0.5 * x * (p2 - p0 + x * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + x * (3.0 * (p1 - p2) + p3 - p0)));
        out[i] = static_cast<float>(val * density_comp);
    }
    return out;
}

static bool resample_with_esp_ae(const float *src, size_t src_len, uint32_t src_rate, uint32_t dst_rate,
                                 std::vector<float> *out_vec)
{
    if (src == nullptr || src_len == 0 || src_rate == 0 || dst_rate == 0 || out_vec == nullptr) {
        return false;
    }

    esp_ae_rate_cvt_cfg_t cfg = {
        .src_rate = src_rate,
        .dest_rate = dst_rate,
        .channel = 1,
        .bits_per_sample = ESP_AE_BIT32,
        .complexity = 3,
        .perf_type = ESP_AE_RATE_CVT_PERF_TYPE_MEMORY,
    };

    esp_ae_rate_cvt_handle_t cvt = nullptr;
    if (esp_ae_rate_cvt_open(&cfg, &cvt) != ESP_AE_ERR_OK || cvt == nullptr) {
        return false;
    }

    /* Measure exact polyphase filter group delay on a unit impulse so resampled IR stays zero-latency. */
    constexpr uint32_t kProbeLen = 128;
    uint32_t probe_max_out = 0;
    size_t group_delay = 0;
    if (esp_ae_rate_cvt_get_max_out_sample_num(cvt, kProbeLen, &probe_max_out) == ESP_AE_ERR_OK && probe_max_out > 0) {
        std::vector<int32_t> probe_in(kProbeLen, 0);
        std::vector<int32_t> probe_out(probe_max_out, 0);
        probe_in[0] = 1 << 28;
        uint32_t probe_actual = probe_max_out;
        if (esp_ae_rate_cvt_process(cvt, reinterpret_cast<esp_ae_sample_t>(probe_in.data()), kProbeLen,
                                    reinterpret_cast<esp_ae_sample_t>(probe_out.data()),
                                    &probe_actual) == ESP_AE_ERR_OK) {
            int32_t best = 0;
            for (uint32_t i = 0; i < probe_actual; ++i) {
                const int32_t mag = probe_out[i] < 0 ? -probe_out[i] : probe_out[i];
                if (mag > best) {
                    best = mag;
                    group_delay = i;
                }
            }
        }
        (void)esp_ae_rate_cvt_reset(cvt);
    }

    /* Limit input window to what can contribute to CAB_IR_MAX_TAPS at dst_rate (+ filter tail). */
    const size_t needed_src =
        static_cast<size_t>(std::ceil(static_cast<double>(CAB_IR_MAX_TAPS + 96) * src_rate / dst_rate)) + 64u;
    const size_t use_src = std::min(src_len, needed_src);
    constexpr size_t kFlushZeros = 96;
    const uint32_t in_total = static_cast<uint32_t>(use_src + kFlushZeros);

    float max_abs = 1.0f;
    for (size_t i = 0; i < use_src; ++i) {
        const float a = std::fabs(src[i]);
        if (a > max_abs) {
            max_abs = a;
        }
    }
    const float to_s32 = 268435456.0f / max_abs; /* Q28 normalized by peak */
    const float from_s32 = (max_abs / 268435456.0f) * static_cast<float>(static_cast<double>(src_rate) / dst_rate);

    std::vector<int32_t> in_s32(in_total, 0);
    for (size_t i = 0; i < use_src; ++i) {
        const double scaled = static_cast<double>(src[i]) * static_cast<double>(to_s32);
        if (scaled >= 2147483520.0) {
            in_s32[i] = 2147483520;
        } else if (scaled <= -2147483520.0) {
            in_s32[i] = -2147483520;
        } else {
            in_s32[i] = static_cast<int32_t>(std::llround(scaled));
        }
    }

    uint32_t max_out = 0;
    if (esp_ae_rate_cvt_get_max_out_sample_num(cvt, in_total, &max_out) != ESP_AE_ERR_OK || max_out == 0) {
        esp_ae_rate_cvt_close(cvt);
        return false;
    }

    std::vector<int32_t> out_s32(max_out, 0);
    uint32_t actual_out = max_out;
    const esp_ae_err_t rc = esp_ae_rate_cvt_process(cvt, reinterpret_cast<esp_ae_sample_t>(in_s32.data()), in_total,
                                                    reinterpret_cast<esp_ae_sample_t>(out_s32.data()), &actual_out);
    esp_ae_rate_cvt_close(cvt);
    if (rc != ESP_AE_ERR_OK || actual_out <= group_delay) {
        return false;
    }

    const size_t expected_len =
        std::max<size_t>(1u, static_cast<size_t>(std::ceil(static_cast<double>(use_src) * dst_rate / src_rate)));
    const size_t avail = static_cast<size_t>(actual_out) - group_delay;
    const size_t keep = std::min(avail, expected_len);
    out_vec->resize(keep);
    for (size_t i = 0; i < keep; ++i) {
        (*out_vec)[i] = static_cast<float>(out_s32[group_delay + i]) * from_s32;
    }
    return true;
}

/* Compute RMS magnitude of H(f) across 32 log-spaced guitar cabinet passband frequencies (120..3200 Hz)
 * so switching between peak-normalized and energy-normalized IRs maintains 0 dB unity loudness. */
static float compute_passband_norm_scale(const float *taps, size_t count, uint32_t sample_rate_hz, float *out_db)
{
    if (taps == nullptr || count == 0 || sample_rate_hz == 0) {
        if (out_db != nullptr) {
            *out_db = 0.0f;
        }
        return 1.0f;
    }

    constexpr int kNumFreqs = 32;
    constexpr double kFMin = 120.0;
    constexpr double kFMax = 3200.0;
    const double log_ratio = std::log(kFMax / kFMin);

    double power_sum = 0.0;
    for (int m = 0; m < kNumFreqs; ++m) {
        const double freq = kFMin * std::exp(log_ratio * static_cast<double>(m) / static_cast<double>(kNumFreqs - 1));
        const double omega = (2.0 * static_cast<double>(kPi) * freq) / static_cast<double>(sample_rate_hz);
        const double cos_w = std::cos(omega);
        const double sin_w = std::sin(omega);
        double c = 1.0;
        double s = 0.0;
        double re = 0.0;
        double im = 0.0;
        for (size_t k = 0; k < count; ++k) {
            const double hk = static_cast<double>(taps[k]);
            re += hk * c;
            im -= hk * s;
            const double next_c = c * cos_w - s * sin_w;
            s = c * sin_w + s * cos_w;
            c = next_c;
        }
        power_sum += re * re + im * im;
    }

    const double rms_mag = std::sqrt(power_sum / static_cast<double>(kNumFreqs));
    if (rms_mag < 1e-5 || !std::isfinite(rms_mag)) {
        if (out_db != nullptr) {
            *out_db = 0.0f;
        }
        return 1.0f;
    }

    double db = -20.0 * std::log10(rms_mag);
    if (db > 24.0) {
        db = 24.0;
    } else if (db < -24.0) {
        db = -24.0;
    }
    if (out_db != nullptr) {
        *out_db = static_cast<float>(db);
    }
    return static_cast<float>(std::pow(10.0, db / 20.0));
}

} // namespace

struct cab_ir {
    float *h_rev;  /* Padded multiple-of-8 reversed taps (+4 guard floats), 128B aligned */
    float *x_hist; /* (taps_padded + CAB_IR_MAX_FRAMES + 4) sliding input history, 128B aligned */
    float *y_work; /* CAB_IR_MAX_FRAMES output workspace (2 x 128B cache lines: [0..31], [32..63]) */
    int taps_padded;
    int active_taps;
    bool in_sram;
};

struct CabSliceJob {
    const float *x_hist;
    const float *h_rev;
    float *y_out;
    int taps_padded;
};

IRAM_ATTR static void cab_ir_convolve_slice(void *ctx, int begin, int end)
{
    const auto *job = static_cast<const CabSliceJob *>(ctx);
    const float *__restrict__ x_hist = job->x_hist;
    const float *__restrict__ h_rev = job->h_rev;
    float *__restrict__ y_out = job->y_out;
    const int T = job->taps_padded;

    int n = begin;
    for (; n + 8 <= end; n += 8) {
        float acc0 = 0.0f;
        float acc1 = 0.0f;
        float acc2 = 0.0f;
        float acc3 = 0.0f;
        float acc4 = 0.0f;
        float acc5 = 0.0f;
        float acc6 = 0.0f;
        float acc7 = 0.0f;

        const float *__restrict__ xp = x_hist + n;
        float x0 = xp[0];
        float x1 = xp[1];
        float x2 = xp[2];
        float x3 = xp[3];
        float x4 = xp[4];
        float x5 = xp[5];
        float x6 = xp[6];
        xp += 7;

        for (int k = 0; k < T; k += 8) {
            float h;
            float x7;

            x7 = xp[0];
            h = h_rev[k + 0];
            acc0 += h * x0;
            acc1 += h * x1;
            acc2 += h * x2;
            acc3 += h * x3;
            acc4 += h * x4;
            acc5 += h * x5;
            acc6 += h * x6;
            acc7 += h * x7;

            x0 = xp[1];
            h = h_rev[k + 1];
            acc0 += h * x1;
            acc1 += h * x2;
            acc2 += h * x3;
            acc3 += h * x4;
            acc4 += h * x5;
            acc5 += h * x6;
            acc6 += h * x7;
            acc7 += h * x0;

            x1 = xp[2];
            h = h_rev[k + 2];
            acc0 += h * x2;
            acc1 += h * x3;
            acc2 += h * x4;
            acc3 += h * x5;
            acc4 += h * x6;
            acc5 += h * x7;
            acc6 += h * x0;
            acc7 += h * x1;

            x2 = xp[3];
            h = h_rev[k + 3];
            acc0 += h * x3;
            acc1 += h * x4;
            acc2 += h * x5;
            acc3 += h * x6;
            acc4 += h * x7;
            acc5 += h * x0;
            acc6 += h * x1;
            acc7 += h * x2;

            x3 = xp[4];
            h = h_rev[k + 4];
            acc0 += h * x4;
            acc1 += h * x5;
            acc2 += h * x6;
            acc3 += h * x7;
            acc4 += h * x0;
            acc5 += h * x1;
            acc6 += h * x2;
            acc7 += h * x3;

            x4 = xp[5];
            h = h_rev[k + 5];
            acc0 += h * x5;
            acc1 += h * x6;
            acc2 += h * x7;
            acc3 += h * x0;
            acc4 += h * x1;
            acc5 += h * x2;
            acc6 += h * x3;
            acc7 += h * x4;

            x5 = xp[6];
            h = h_rev[k + 6];
            acc0 += h * x6;
            acc1 += h * x7;
            acc2 += h * x0;
            acc3 += h * x1;
            acc4 += h * x2;
            acc5 += h * x3;
            acc6 += h * x4;
            acc7 += h * x5;

            x6 = xp[7];
            h = h_rev[k + 7];
            acc0 += h * x7;
            acc1 += h * x0;
            acc2 += h * x1;
            acc3 += h * x2;
            acc4 += h * x3;
            acc5 += h * x4;
            acc6 += h * x5;
            acc7 += h * x6;

            xp += 8;
        }

        y_out[n + 0] = acc0;
        y_out[n + 1] = acc1;
        y_out[n + 2] = acc2;
        y_out[n + 3] = acc3;
        y_out[n + 4] = acc4;
        y_out[n + 5] = acc5;
        y_out[n + 6] = acc6;
        y_out[n + 7] = acc7;
    }

    for (; n < end; ++n) {
        float sum = 0.0f;
        (void)dsps_dotprod_f32(&x_hist[n], h_rev, &sum, T);
        y_out[n] = sum;
    }
}

void cab_ir_set_parallel_runner(cab_ir_runner_fn runner)
{
    s_parallel_runner = runner;
}

esp_err_t cab_ir_create_from_taps(const float *taps, size_t tap_count, uint32_t sample_rate_hz, bool normalize_passband,
                                  cab_ir_t **out_ir, cab_ir_meta_t *out_meta)
{
    if (taps == nullptr || tap_count == 0 || out_ir == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    const size_t active = std::min<size_t>(tap_count, CAB_IR_MAX_TAPS);
    std::vector<float> work(taps, taps + active);

    /* Smooth 64-tap raised-cosine tail fade when truncating IRs longer than 1024 taps. */
    if (tap_count > CAB_IR_MAX_TAPS && active >= static_cast<size_t>(kFadeOutTaps)) {
        const size_t fade_start = active - static_cast<size_t>(kFadeOutTaps);
        for (int i = 0; i < kFadeOutTaps; ++i) {
            const float w = 0.5f * (1.0f + std::cos(kPi * static_cast<float>(i + 1) / static_cast<float>(kFadeOutTaps)));
            work[fade_start + static_cast<size_t>(i)] *= w;
        }
    }

    float norm_db = 0.0f;
    if (normalize_passband) {
        const float scale = compute_passband_norm_scale(work.data(), active, sample_rate_hz, &norm_db);
        for (size_t i = 0; i < active; ++i) {
            work[i] *= scale;
        }
    }

    const int taps_padded = static_cast<int>((active + 7u) & ~static_cast<size_t>(7u));
    const int pad = taps_padded - static_cast<int>(active);

    cab_ir_t *ir = static_cast<cab_ir_t *>( std::calloc(1, sizeof(cab_ir_t)));
    if (ir == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    bool h_sram = false;
    bool x_sram = false;
    bool y_sram = false;
    ir->h_rev = alloc_prefer_l2mem<float>(static_cast<size_t>(taps_padded) + 4u, &h_sram);
    ir->x_hist = alloc_prefer_l2mem<float>(static_cast<size_t>(taps_padded + CAB_IR_MAX_FRAMES) + 4u, &x_sram);
    ir->y_work = alloc_prefer_l2mem<float>(static_cast<size_t>(CAB_IR_MAX_FRAMES), &y_sram);
    if (ir->h_rev == nullptr || ir->x_hist == nullptr || ir->y_work == nullptr) {
        cab_ir_free(ir);
        return ESP_ERR_NO_MEM;
    }

    for (size_t j = 0; j < active; ++j) {
        ir->h_rev[static_cast<size_t>(pad) + j] = work[active - 1u - j];
    }
    ir->taps_padded = taps_padded;
    ir->active_taps = static_cast<int>(active);
    ir->in_sram = h_sram && x_sram && y_sram;

    if (out_meta != nullptr) {
        out_meta->active_taps = static_cast<uint32_t>(active);
        out_meta->target_sample_rate_hz = sample_rate_hz;
        out_meta->in_sram = ir->in_sram;
        out_meta->norm_gain_db = norm_db;
    }

    *out_ir = ir;
    return ESP_OK;
}

static uint32_t read_u32_le(const uint8_t *b, int n)
{
    uint32_t v = 0;
    for (int i = 0; i < n; ++i) {
        v |= static_cast<uint32_t>(b[i]) << (8 * i);
    }
    return v;
}

/* Standalone RIFF/WAVE decoder (16/24/32-bit PCM, IEEE float32, WAVE_FORMAT_EXTENSIBLE).
 * Extracts channel 0 (Left) and caps read length to what CAB_IR_MAX_TAPS requires. */
static bool load_wav_ir_mono(const char *wav_path, uint32_t target_sr_hz, std::vector<float> *out_mono,
                             double *out_wav_sr, int *out_wav_ch, size_t *out_total_frames, char *err_buf,
                             size_t err_len)
{
    auto fail = [&](const char *msg) -> bool {
        if (err_buf != nullptr && err_len > 0) {
            std::snprintf(err_buf, err_len, "%s", msg);
        }
        return false;
    };

    FILE *fp = std::fopen(wav_path, "rb");
    if (fp == nullptr) {
        return fail("Cannot open WAV file");
    }
    if (std::fseek(fp, 0, SEEK_END) != 0) {
        std::fclose(fp);
        return fail("WAV seek failed");
    }
    const long fsz = std::ftell(fp);
    if (fsz < 12) {
        std::fclose(fp);
        return fail("Missing RIFF/WAVE header");
    }
    const uint64_t file_size = static_cast<uint64_t>(fsz);
    std::rewind(fp);

    uint8_t hdr[12]{};
    if (std::fread(hdr, 1, 12, fp) != 12 || std::memcmp(hdr, "RIFF", 4) != 0 ||
        std::memcmp(hdr + 8, "WAVE", 4) != 0) {
        std::fclose(fp);
        return fail("Expected RIFF/WAVE header");
    }
    const uint64_t riff_end = std::min<uint64_t>(file_size, static_cast<uint64_t>(read_u32_le(hdr + 4, 4)) + 8ull);

    bool have_fmt = false;
    bool have_data = false;
    uint32_t format = 0, channels = 0, rate = 0, align = 0, bits = 0, data_size = 0;
    long data_pos = 0;

    for (uint64_t pos = 12; pos + 8 <= riff_end;) {
        if (std::fseek(fp, static_cast<long>(pos), SEEK_SET) != 0) {
            break;
        }
        uint8_t chdr[8]{};
        if (std::fread(chdr, 1, 8, fp) != 8) {
            break;
        }
        const uint32_t csize = read_u32_le(chdr + 4, 4);
        const uint64_t padded = static_cast<uint64_t>(csize) + (csize & 1u);
        pos += 8;
        if (pos + csize > file_size) {
            std::fclose(fp);
            return fail("Truncated RIFF chunk");
        }

        if (std::memcmp(chdr, "fmt ", 4) == 0) {
            if (have_fmt || csize < 16) {
                std::fclose(fp);
                return fail("Invalid WAV fmt chunk");
            }
            uint8_t fmt[40]{};
            const size_t rd = std::min<size_t>(csize, sizeof(fmt));
            if (std::fread(fmt, 1, rd, fp) != rd) {
                std::fclose(fp);
                return fail("Truncated WAV fmt chunk");
            }
            format = read_u32_le(fmt, 2);
            channels = read_u32_le(fmt + 2, 2);
            rate = read_u32_le(fmt + 4, 4);
            align = read_u32_le(fmt + 12, 2);
            bits = read_u32_le(fmt + 14, 2);

            if (format == 65534u) {
                static const uint8_t kGuidTail[12] = {0, 0, 0x10, 0, 0x80, 0, 0, 0xAA, 0, 0x38, 0x9B, 0x71};
                if (csize < 40 || std::memcmp(fmt + 28, kGuidTail, sizeof(kGuidTail)) != 0) {
                    std::fclose(fp);
                    return fail("Unsupported extensible WAV subtype");
                }
                const uint32_t valid_bits = read_u32_le(fmt + 18, 2);
                format = read_u32_le(fmt + 24, 4);
                if (valid_bits == 0 || valid_bits > bits || (format == 3u && valid_bits != bits)) {
                    std::fclose(fp);
                    return fail("Invalid extensible WAV valid_bits");
                }
            }
            if (channels < 1 || channels > 8 || rate == 0 ||
                !((format == 1u && (bits == 16 || bits == 24 || bits == 32)) || (format == 3u && bits == 32)) ||
                align != channels * (bits / 8u)) {
                std::fclose(fp);
                return fail("WAV must be 16/24/32-bit PCM or 32-bit float");
            }
            have_fmt = true;
        } else if (std::memcmp(chdr, "data", 4) == 0) {
            if (!have_fmt) {
                std::fclose(fp);
                return fail("WAV data chunk precedes fmt");
            }
            data_pos = static_cast<long>(pos);
            data_size = csize;
            have_data = true;
            break;
        }

        if (padded > riff_end - pos) {
            break;
        }
        pos += padded;
    }

    if (!have_fmt || !have_data || data_size < align) {
        std::fclose(fp);
        return fail("Missing or empty WAV sample data");
    }

    const size_t total_frames = data_size / align;
    const size_t max_needed =
        static_cast<size_t>(std::ceil(static_cast<double>(CAB_IR_MAX_TAPS + 128) * rate / target_sr_hz)) + 128u;
    const size_t frames_to_read = std::min(total_frames, max_needed);
    const size_t bps = bits / 8u;
    const double pcm_norm = (format == 1u) ? static_cast<double>(1ULL << (bits - 1u)) : 1.0;

    if (std::fseek(fp, data_pos, SEEK_SET) != 0) {
        std::fclose(fp);
        return fail("WAV data seek failed");
    }

    std::vector<uint8_t> raw_bytes(frames_to_read * align);
    if (std::fread(raw_bytes.data(), 1, raw_bytes.size(), fp) != raw_bytes.size()) {
        std::fclose(fp);
        return fail("Truncated WAV sample stream");
    }
    std::fclose(fp);

    out_mono->resize(frames_to_read);
    for (size_t f = 0; f < frames_to_read; ++f) {
        const uint8_t *sp = raw_bytes.data() + f * align; /* Channel 0 (Left) */
        const uint32_t raw = read_u32_le(sp, static_cast<int>(bps));
        float sample = 0.0f;
        if (format == 3u) {
            std::memcpy(&sample, &raw, sizeof(sample));
            if (!std::isfinite(sample)) {
                return fail("Non-finite float sample in WAV");
            }
        } else {
            const int64_t signed_v =
                (raw & (1u << (bits - 1u))) ? (static_cast<int64_t>(raw) - (1LL << bits)) : static_cast<int64_t>(raw);
            sample = static_cast<float>(static_cast<double>(signed_v) / pcm_norm);
        }
        (*out_mono)[f] = sample;
    }

    *out_wav_sr = static_cast<double>(rate);
    *out_wav_ch = static_cast<int>(channels);
    *out_total_frames = total_frames;
    return true;
}

esp_err_t cab_ir_load_wav(const char *wav_path, uint32_t target_sample_rate_hz, cab_ir_t **out_ir,
                          cab_ir_meta_t *out_meta, char *err_buf, size_t err_buf_len)
{
    if (err_buf != nullptr && err_buf_len > 0) {
        err_buf[0] = '\0';
    }
    if (wav_path == nullptr || target_sample_rate_hz == 0 || out_ir == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    double wav_sr = 0.0;
    int wav_ch = 0;
    size_t raw_frames = 0;
    std::vector<float> decoded;
    if (!load_wav_ir_mono(wav_path, target_sample_rate_hz, &decoded, &wav_sr, &wav_ch, &raw_frames, err_buf,
                          err_buf_len)) {
        return ESP_FAIL;
    }

    const size_t read_frames = decoded.size();
    const uint32_t src_sr_u32 = static_cast<uint32_t>(std::llround(wav_sr));
    const bool need_resample = (src_sr_u32 != target_sample_rate_hz);

    std::vector<float> mono_target;
    bool used_ae = false;
    if (need_resample) {
        if (resample_with_esp_ae(decoded.data(), read_frames, src_sr_u32, target_sample_rate_hz, &mono_target)) {
            used_ae = true;
        } else {
            mono_target = resample_cubic_fallback(decoded.data(), read_frames, wav_sr,
                                                  static_cast<double>(target_sample_rate_hz));
        }
    } else {
        const size_t copy_n = std::min<size_t>(read_frames, CAB_IR_MAX_TAPS + 1u);
        mono_target.assign(decoded.begin(), decoded.begin() + static_cast<std::ptrdiff_t>(copy_n));
    }

    /* Release full WAV vector before allocating L2MEM FIR buffers. */
    std::vector<float>().swap(decoded);

    cab_ir_meta_t meta = {};
    meta.raw_frames = static_cast<uint32_t>(raw_frames);
    meta.resampled_frames =
        need_resample ? static_cast<uint32_t>(mono_target.size()) : static_cast<uint32_t>(raw_frames);
    meta.wav_sample_rate_hz = wav_sr;
    meta.wav_channels = wav_ch;
    meta.resampled = need_resample;
    meta.used_esp_ae_rate_cvt = used_ae;

    const esp_err_t rc =
        cab_ir_create_from_taps(mono_target.data(), mono_target.size(), target_sample_rate_hz, true, out_ir, &meta);
    if (rc != ESP_OK) {
        if (err_buf != nullptr && err_buf_len > 0) {
            std::snprintf(err_buf, err_buf_len, "Insufficient memory for Cabinet IR");
        }
        return rc;
    }

    if (out_meta != nullptr) {
        *out_meta = meta;
    }
    return ESP_OK;
}

esp_err_t cab_ir_inspect_wav_buffer(const void *data, size_t size, cab_ir_meta_t *out_meta, char *err_buf,
                                    size_t err_buf_len)
{
    auto fail = [&](esp_err_t code, const char *msg) -> esp_err_t {
        if (err_buf != nullptr && err_buf_len > 0) {
            std::snprintf(err_buf, err_buf_len, "%s", msg);
        }
        return code;
    };

    if (err_buf != nullptr && err_buf_len > 0) {
        err_buf[0] = '\0';
    }
    if (data == nullptr || out_meta == nullptr) {
        return fail(ESP_ERR_INVALID_ARG, "Invalid WAV buffer arguments");
    }
    std::memset(out_meta, 0, sizeof(*out_meta));
    if (size < 44u) {
        return fail(ESP_FAIL, "Missing RIFF/WAVE header");
    }

    const uint8_t *buf = static_cast<const uint8_t *>(data);
    if (std::memcmp(buf, "RIFF", 4) != 0 || std::memcmp(buf + 8, "WAVE", 4) != 0) {
        return fail(ESP_FAIL, "Expected RIFF/WAVE header");
    }
    const size_t riff_end =
        std::min<size_t>(size, static_cast<size_t>(read_u32_le(buf + 4, 4)) + 8u);

    bool have_fmt = false;
    bool have_data = false;
    uint32_t format = 0, channels = 0, rate = 0, align = 0, bits = 0, data_size = 0;
    size_t data_pos = 0;

    for (size_t pos = 12u; pos + 8u <= riff_end;) {
        const uint8_t *chdr = buf + pos;
        const uint32_t csize = read_u32_le(chdr + 4, 4);
        const size_t padded = static_cast<size_t>(csize) + (csize & 1u);
        pos += 8u;
        if (csize > size - pos) {
            return fail(ESP_FAIL, "Truncated RIFF chunk");
        }

        if (std::memcmp(chdr, "fmt ", 4) == 0) {
            if (have_fmt || csize < 16u) {
                return fail(ESP_FAIL, "Invalid WAV fmt chunk");
            }
            const uint8_t *fmt = buf + pos;
            format = read_u32_le(fmt, 2);
            channels = read_u32_le(fmt + 2, 2);
            rate = read_u32_le(fmt + 4, 4);
            align = read_u32_le(fmt + 12, 2);
            bits = read_u32_le(fmt + 14, 2);

            if (format == 65534u) {
                static const uint8_t kGuidTail[12] = {0, 0, 0x10, 0, 0x80, 0, 0, 0xAA, 0, 0x38, 0x9B, 0x71};
                if (csize < 40u || std::memcmp(fmt + 28, kGuidTail, sizeof(kGuidTail)) != 0) {
                    return fail(ESP_ERR_NOT_SUPPORTED, "Unsupported extensible WAV subtype");
                }
                const uint32_t valid_bits = read_u32_le(fmt + 18, 2);
                format = read_u32_le(fmt + 24, 4);
                if (valid_bits == 0 || valid_bits > bits || (format == 3u && valid_bits != bits)) {
                    return fail(ESP_FAIL, "Invalid extensible WAV valid_bits");
                }
            }
            if (channels < 1u || channels > 8u || rate < 8000u || rate > 192000u ||
                !((format == 1u && (bits == 16u || bits == 24u || bits == 32u)) || (format == 3u && bits == 32u)) ||
                align != channels * (bits / 8u)) {
                return fail(ESP_ERR_NOT_SUPPORTED, "WAV must be 8..192 kHz 16/24/32-bit PCM or 32-bit float");
            }
            have_fmt = true;
        } else if (std::memcmp(chdr, "data", 4) == 0) {
            if (!have_fmt) {
                return fail(ESP_FAIL, "WAV data chunk precedes fmt");
            }
            data_pos = pos;
            data_size = csize;
            have_data = true;
            break;
        }

        if (padded > riff_end - pos) {
            break;
        }
        pos += padded;
    }

    if (!have_fmt || !have_data || data_size < align || data_pos + data_size > size) {
        return fail(ESP_FAIL, "Missing or truncated WAV sample data");
    }

    const size_t total_frames = data_size / align;
    if (format == 3u) {
        const size_t check_frames = std::min<size_t>(total_frames, CAB_IR_MAX_TAPS + 256u);
        for (size_t f = 0; f < check_frames; ++f) {
            const uint32_t raw = read_u32_le(buf + data_pos + f * align, 4);
            float sample = 0.0f;
            std::memcpy(&sample, &raw, sizeof(sample));
            if (!std::isfinite(sample)) {
                return fail(ESP_FAIL, "Non-finite float sample in WAV");
            }
        }
    }

    out_meta->raw_frames = static_cast<uint32_t>(total_frames);
    out_meta->wav_sample_rate_hz = static_cast<double>(rate);
    out_meta->wav_channels = static_cast<int>(channels);
    out_meta->resampled = (rate != 48000u);
    const size_t est_48k =
        static_cast<size_t>(std::max(1.0, std::floor(static_cast<double>(total_frames) * 48000.0 / rate)));
    out_meta->resampled_frames = static_cast<uint32_t>(est_48k);
    out_meta->active_taps = static_cast<uint32_t>(std::min<size_t>(est_48k, CAB_IR_MAX_TAPS));
    return ESP_OK;
}

void cab_ir_free(cab_ir_t *ir)
{
    if (ir == nullptr) {
        return;
    }
    if (ir->h_rev != nullptr) {
        heap_caps_free(ir->h_rev);
    }
    if (ir->x_hist != nullptr) {
        heap_caps_free(ir->x_hist);
    }
    if (ir->y_work != nullptr) {
        heap_caps_free(ir->y_work);
    }
    std::free(ir);
}

void cab_ir_reset(cab_ir_t *ir)
{
    if (ir == nullptr || ir->x_hist == nullptr) {
        return;
    }
    std::memset(ir->x_hist, 0, static_cast<size_t>(ir->taps_padded + CAB_IR_MAX_FRAMES) * sizeof(float));
}

IRAM_ATTR void cab_ir_process_f32(cab_ir_t *ir, float *mono_samples, int frames)
{
    if (ir == nullptr || mono_samples == nullptr || frames <= 0 || frames > CAB_IR_MAX_FRAMES) {
        return;
    }

    const int T = ir->taps_padded;
    std::memcpy(&ir->x_hist[T - 1], mono_samples, static_cast<size_t>(frames) * sizeof(float));

    CabSliceJob job = {
        .x_hist = ir->x_hist,
        .h_rev = ir->h_rev,
        .y_out = ir->y_work,
        .taps_padded = T,
    };

    if (frames == 64 && s_parallel_runner != nullptr && T >= 64) {
        s_parallel_runner(cab_ir_convolve_slice, &job);
    } else {
        cab_ir_convolve_slice(&job, 0, frames);
    }

    std::memmove(&ir->x_hist[0], &ir->x_hist[frames], static_cast<size_t>(T - 1) * sizeof(float));
    std::memcpy(mono_samples, ir->y_work, static_cast<size_t>(frames) * sizeof(float));
}

bool cab_ir_self_test(float *out_max_abs_err)
{
    constexpr size_t kTestTaps = CAB_IR_MAX_TAPS;
    constexpr int kBlocks = 3;
    constexpr int kTotalFrames = kBlocks * CAB_IR_MAX_FRAMES;

    std::vector<float> h(kTestTaps);
    for (size_t k = 0; k < kTestTaps; ++k) {
        const float env = std::exp(-static_cast<float>(k) * 0.0065f);
        h[k] = env * (0.55f * std::sin(0.19f * static_cast<float>(k)) +
                      0.30f * std::cos(0.047f * static_cast<float>(k)));
    }

    cab_ir_t *ir = nullptr;
    if (cab_ir_create_from_taps(h.data(), h.size(), 48000, false, &ir, nullptr) != ESP_OK || ir == nullptr) {
        if (out_max_abs_err != nullptr) {
            *out_max_abs_err = 1.0f;
        }
        return false;
    }

    std::vector<float> x(kTotalFrames);
    for (int n = 0; n < kTotalFrames; ++n) {
        x[static_cast<size_t>(n)] =
            0.45f * std::sin(0.113f * static_cast<float>(n)) - 0.25f * std::cos(0.371f * static_cast<float>(n));
    }

    std::vector<float> y_dut = x;
    const cab_ir_runner_fn saved_runner = s_parallel_runner;
    s_parallel_runner = nullptr;
    for (int b = 0; b < kBlocks; ++b) {
        cab_ir_process_f32(ir, &y_dut[static_cast<size_t>(b * CAB_IR_MAX_FRAMES)], CAB_IR_MAX_FRAMES);
    }
    s_parallel_runner = saved_runner;
    cab_ir_free(ir);

    float max_err = 0.0f;
    for (int n = 0; n < kTotalFrames; ++n) {
        double ref = 0.0;
        const size_t k_max = std::min<size_t>(kTestTaps, static_cast<size_t>(n) + 1u);
        for (size_t k = 0; k < k_max; ++k) {
            ref += static_cast<double>(h[k]) * static_cast<double>(x[static_cast<size_t>(n) - k]);
        }
        const float err = std::fabs(y_dut[static_cast<size_t>(n)] - static_cast<float>(ref));
        if (err > max_err) {
            max_err = err;
        }
    }

    if (out_max_abs_err != nullptr) {
        *out_max_abs_err = max_err;
    }
    return max_err < 1e-4f;
}
