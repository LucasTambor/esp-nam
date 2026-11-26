#include "a2_esp_s3.h"

#include "namb.h"

#include <NAM/dsp.h>
#include <NAM/wavenet/a2_fast.h>

#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

#include <dsps_dotprod.h>

#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace nam::wavenet::a2_esp_s3
{

using nam::wavenet::a2_fast::kDilations;
using nam::wavenet::a2_fast::kHeadKernelSize;
using nam::wavenet::a2_fast::kKernelSizes;
using nam::wavenet::a2_fast::kLeakySlope;
using nam::wavenet::a2_fast::kNumLayers;

namespace
{

struct AlignedF32
{
    float *ptr = nullptr;
    size_t count = 0;

    void alloc(size_t n, const char *tag)
    {
        free_ptr();
        if (n == 0) {
            return;
        }
        count = n;
        const size_t bytes = n * sizeof(float);
        ptr = static_cast<float *>(heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        if (ptr == nullptr) {
            ptr = static_cast<float *>(heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (ptr != nullptr) {
                ESP_LOGW("a2_esp_s3", "SPIRAM fallback for %s (%zu bytes)", tag, bytes);
            }
        }
        if (ptr == nullptr) {
            throw std::runtime_error(std::string("a2_esp_s3: alloc failed for ") + tag);
        }
        std::memset(ptr, 0, bytes);
    }

    void free_ptr()
    {
        if (ptr != nullptr) {
            heap_caps_free(ptr);
            ptr = nullptr;
        }
        count = 0;
    }

    ~AlignedF32() { free_ptr(); }

    AlignedF32() = default;
    AlignedF32(const AlignedF32 &) = delete;
    AlignedF32 &operator=(const AlignedF32 &) = delete;
};

template <int Channels>
class A2EspS3Model;

template <int Channels>
class A2EspS3Model : public DSP, public A2EspS3WorkerModel
{
public:
    static constexpr int kChannels = Channels;
    static constexpr int kBottleneck = Channels;
    static constexpr int kHeadIn = Channels;

    A2EspS3Model(std::vector<float> weights, double expected_sample_rate);
    ~A2EspS3Model() override;

    void process(NAM_SAMPLE **input, NAM_SAMPLE **output, int num_frames) override;
    void prewarm() override;
    int GetPrewarmSamples() override { return _prewarm_samples; }

    void run_layer_frames(int layer_idx, const float *cond, int begin, int end) override;
    void run_head_frames(float *output, int begin, int end) override;

protected:
    void SetMaxBufferSize(int maxBufferSize) override;

private:
    struct Layer
    {
        int kernel_size = 0;
        int dilation = 0;
        int max_lookback = 0;

        std::vector<float> conv_w;
        std::array<float, Channels> conv_b{};

        std::array<float, Channels> mixin_w{};

        std::array<float, Channels * Channels> l1x1_w{};
        std::array<float, Channels> l1x1_b{};

        AlignedF32 history;
        int history_cols = 0;
        int write_pos = 0;
    };

    std::array<Layer, kNumLayers> _layers;

    std::array<float, Channels> _rechannel_w{};
    std::array<std::array<float, Channels>, kHeadKernelSize> _head_w{};
    float _head_b = 0.0f;
    float _head_scale = 1.0f;
    std::array<float, static_cast<size_t>(kHeadKernelSize) * Channels> _head_w_packed{};

    AlignedF32 _head_history;
    int _head_history_cols = 0;
    int _head_write_pos = 0;

    AlignedF32 _layer_in;
    AlignedF32 _head_sum;
    AlignedF32 _z;
    AlignedF32 _cond;
    AlignedF32 _head_out;
    AlignedF32 _head_gather;

    int _prewarm_samples = 0;
    int _active_num_frames = 0;

    void _load_weights(std::vector<float> &weights);
    void _ring_write(Layer &L, int num_frames);
    void _head_ring_write(int num_frames);
    void _layer_forward(int layer_idx, const float *cond, int num_frames);

    template <int KernelSize>
    void _layer_forward_k(Layer &L, const float *cond, int num_frames, int begin, int end);

    [[maybe_unused]] void _layer_forward_3ch(Layer &L, const float *cond, int num_frames, int begin, int end);
    void _head_forward(float *output, int num_frames);
    void _head_forward_range(float *output, int num_frames, int begin, int end);
};

template <int Channels>
A2EspS3Model<Channels>::A2EspS3Model(std::vector<float> weights, double expected_sample_rate)
    : DSP(/*in_channels=*/1, /*out_channels=*/1, expected_sample_rate)
{
    for (int i = 0; i < kNumLayers; i++) {
        _layers[i].kernel_size = kKernelSizes[i];
        _layers[i].dilation = kDilations[i];
        _layers[i].max_lookback = (kKernelSizes[i] - 1) * kDilations[i];
        _layers[i].conv_w.assign(static_cast<size_t>(kKernelSizes[i]) * Channels * Channels, 0.0f);
    }

    _load_weights(weights);

    int prewarm = 1;
    for (int i = 0; i < kNumLayers; i++) {
        prewarm += _layers[i].max_lookback;
    }
    prewarm += kHeadKernelSize - 1;
    _prewarm_samples = prewarm;

    for (int k = 0; k < kHeadKernelSize; k++) {
        for (int j = 0; j < Channels; j++) {
            _head_w_packed[static_cast<size_t>(k) * Channels + j] = _head_w[k][j];
        }
    }
}

template <int Channels>
A2EspS3Model<Channels>::~A2EspS3Model()
{
    for (auto &L : _layers) {
        L.history.free_ptr();
    }
    _head_history.free_ptr();
    _layer_in.free_ptr();
    _head_sum.free_ptr();
    _z.free_ptr();
    _cond.free_ptr();
    _head_out.free_ptr();
    _head_gather.free_ptr();
}

template <int Channels>
void A2EspS3Model<Channels>::_load_weights(std::vector<float> &weights)
{
    auto it = weights.begin();
    const auto end = weights.end();

    auto take = [&]() -> float {
        if (it == end) {
            throw std::runtime_error("A2EspS3Model: weight stream exhausted");
        }
        return *it++;
    };

    for (int i = 0; i < Channels; i++) {
        _rechannel_w[i] = take();
    }

    for (int li = 0; li < kNumLayers; li++) {
        Layer &L = _layers[li];
        const int K = L.kernel_size;

        for (int i = 0; i < Channels; i++) {
            for (int j = 0; j < Channels; j++) {
                for (int k = 0; k < K; k++) {
                    L.conv_w[static_cast<size_t>(k) * Channels * Channels + j * Channels + i] = take();
                }
            }
        }
        for (int i = 0; i < Channels; i++) {
            L.conv_b[i] = take();
        }

        for (int i = 0; i < Channels; i++) {
            L.mixin_w[i] = take();
        }

        for (int i = 0; i < Channels; i++) {
            for (int j = 0; j < Channels; j++) {
                L.l1x1_w[j * Channels + i] = take();
            }
        }
        for (int i = 0; i < Channels; i++) {
            L.l1x1_b[i] = take();
        }
    }

    for (int j = 0; j < Channels; j++) {
        for (int k = 0; k < kHeadKernelSize; k++) {
            _head_w[k][j] = take();
        }
    }
    _head_b = take();
    _head_scale = take();

    if (it != end) {
        std::stringstream ss;
        ss << "A2EspS3Model: weight stream has " << std::distance(it, end) << " trailing values";
        throw std::runtime_error(ss.str());
    }
}

template <int Channels>
void A2EspS3Model<Channels>::SetMaxBufferSize(int maxBufferSize)
{
    DSP::SetMaxBufferSize(maxBufferSize);

    _layer_in.alloc(static_cast<size_t>(Channels) * maxBufferSize, "layer_in");
    _head_sum.alloc(static_cast<size_t>(Channels) * maxBufferSize, "head_sum");
    _z.alloc(static_cast<size_t>(Channels) * maxBufferSize, "z");
    _cond.alloc(static_cast<size_t>(maxBufferSize), "cond");
    _head_out.alloc(static_cast<size_t>(maxBufferSize), "head_out");
    _head_gather.alloc(static_cast<size_t>(kHeadKernelSize) * Channels, "head_gather");

    for (auto &L : _layers) {
        L.history_cols = L.max_lookback + 2 * maxBufferSize;
        L.history.alloc(static_cast<size_t>(Channels) * L.history_cols, "layer_history");
        L.write_pos = L.max_lookback;
    }

    const int head_lookback = kHeadKernelSize - 1;
    _head_history_cols = head_lookback + 2 * maxBufferSize;
    _head_history.alloc(static_cast<size_t>(Channels) * _head_history_cols, "head_history");
    _head_write_pos = head_lookback;
}

template <int Channels>
void A2EspS3Model<Channels>::prewarm()
{
    DSP::prewarm();
}

template <int Channels>
void A2EspS3Model<Channels>::_ring_write(Layer &L, int num_frames)
{
    if (L.write_pos + num_frames > L.history_cols) {
        const int keep = L.max_lookback;
        std::memmove(L.history.ptr, L.history.ptr + static_cast<size_t>(L.write_pos - keep) * Channels,
                     static_cast<size_t>(keep) * Channels * sizeof(float));
        L.write_pos = keep;
    }
    std::memcpy(L.history.ptr + static_cast<size_t>(L.write_pos) * Channels, _layer_in.ptr,
                static_cast<size_t>(num_frames) * Channels * sizeof(float));
    L.write_pos += num_frames;
}

template <int Channels>
void A2EspS3Model<Channels>::_head_ring_write(int num_frames)
{
    const int keep = kHeadKernelSize - 1;
    if (_head_write_pos + num_frames > _head_history_cols) {
        std::memmove(_head_history.ptr,
                     _head_history.ptr + static_cast<size_t>(_head_write_pos - keep) * Channels,
                     static_cast<size_t>(keep) * Channels * sizeof(float));
        _head_write_pos = keep;
    }
    std::memcpy(_head_history.ptr + static_cast<size_t>(_head_write_pos) * Channels, _head_sum.ptr,
                static_cast<size_t>(num_frames) * Channels * sizeof(float));
    _head_write_pos += num_frames;
}

template <int Channels>
IRAM_ATTR void A2EspS3Model<Channels>::_layer_forward_3ch(Layer &L, const float *cond, int num_frames, int begin,
                                                        int end)
{
    const int kernel_size = L.kernel_size;
    const int D = L.dilation;
    const int base = L.write_pos - num_frames;

    auto tap_base_phys = [&](int taps_back) { return base - taps_back * D; };

    float *z = _z.ptr;

    if (kernel_size == 6 || kernel_size == 15) {
        const int Ksz = kernel_size;

        {
            const float *wk = &L.conv_w[0];
            const int tap_base = tap_base_phys(Ksz - 1);
            const float w0 = wk[0], w1 = wk[1], w2 = wk[2];
            const float w3 = wk[3], w4 = wk[4], w5 = wk[5];
            const float w6 = wk[6], w7 = wk[7], w8 = wk[8];
            const float cb0 = L.conv_b[0], cb1 = L.conv_b[1], cb2 = L.conv_b[2];
            for (int f = begin; f < end; f++) {
                const float *src = &L.history.ptr[static_cast<size_t>(tap_base + f) * 3];
                float a0 = cb0 + w0 * src[0];
                float a1 = cb1 + w1 * src[0];
                float a2 = cb2 + w2 * src[0];
                a0 += w3 * src[1];
                a1 += w4 * src[1];
                a2 += w5 * src[1];
                a0 += w6 * src[2];
                a1 += w7 * src[2];
                a2 += w8 * src[2];
                float *zf = z + static_cast<size_t>(f) * 3;
                zf[0] = a0;
                zf[1] = a1;
                zf[2] = a2;
            }
        }

        for (int k = 1; k < Ksz - 1; k++) {
            const float *wk = &L.conv_w[static_cast<size_t>(k) * 9];
            const int tap_base = tap_base_phys(Ksz - 1 - k);
            const float w0 = wk[0], w1 = wk[1], w2 = wk[2];
            const float w3 = wk[3], w4 = wk[4], w5 = wk[5];
            const float w6 = wk[6], w7 = wk[7], w8 = wk[8];
            for (int f = begin; f < end; f++) {
                const float *src = &L.history.ptr[static_cast<size_t>(tap_base + f) * 3];
                float *zf = z + static_cast<size_t>(f) * 3;
                float a0 = zf[0] + w0 * src[0];
                float a1 = zf[1] + w1 * src[0];
                float a2 = zf[2] + w2 * src[0];
                a0 += w3 * src[1];
                a1 += w4 * src[1];
                a2 += w5 * src[1];
                a0 += w6 * src[2];
                a1 += w7 * src[2];
                a2 += w8 * src[2];
                zf[0] = a0;
                zf[1] = a1;
                zf[2] = a2;
            }
        }
        const float *wk_last = &L.conv_w[static_cast<size_t>(Ksz - 1) * 9];
        const int tap_base_last = tap_base_phys(0);
        const float cw0 = wk_last[0], cw1 = wk_last[1], cw2 = wk_last[2];
        const float cw3 = wk_last[3], cw4 = wk_last[4], cw5 = wk_last[5];
        const float cw6 = wk_last[6], cw7 = wk_last[7], cw8 = wk_last[8];
        const float mw0 = L.mixin_w[0], mw1 = L.mixin_w[1], mw2 = L.mixin_w[2];
        const float lw00 = L.l1x1_w[0], lw01 = L.l1x1_w[1], lw02 = L.l1x1_w[2];
        const float lw10 = L.l1x1_w[3], lw11 = L.l1x1_w[4], lw12 = L.l1x1_w[5];
        const float lw20 = L.l1x1_w[6], lw21 = L.l1x1_w[7], lw22 = L.l1x1_w[8];
        const float lb0 = L.l1x1_b[0], lb1 = L.l1x1_b[1], lb2 = L.l1x1_b[2];

        for (int f = begin; f < end; f++) {
            const float *src = &L.history.ptr[static_cast<size_t>(tap_base_last + f) * 3];
            const float *zf_mem = z + static_cast<size_t>(f) * 3;
            float a0 = zf_mem[0] + cw0 * src[0];
            float a1 = zf_mem[1] + cw1 * src[0];
            float a2 = zf_mem[2] + cw2 * src[0];
            a0 += cw3 * src[1];
            a1 += cw4 * src[1];
            a2 += cw5 * src[1];
            a0 += cw6 * src[2];
            a1 += cw7 * src[2];
            a2 += cw8 * src[2];
            const float cf = cond[f];
            a0 += mw0 * cf;
            a1 += mw1 * cf;
            a2 += mw2 * cf;
            a0 = (a0 >= 0.0f) ? a0 : a0 * kLeakySlope;
            a1 = (a1 >= 0.0f) ? a1 : a1 * kLeakySlope;
            a2 = (a2 >= 0.0f) ? a2 : a2 * kLeakySlope;
            float *hsum = &_head_sum.ptr[static_cast<size_t>(f) * 3];
            hsum[0] += a0;
            hsum[1] += a1;
            hsum[2] += a2;
            float *lin = &_layer_in.ptr[static_cast<size_t>(f) * 3];
            lin[0] += lb0 + lw00 * a0 + lw10 * a1 + lw20 * a2;
            lin[1] += lb1 + lw01 * a0 + lw11 * a1 + lw21 * a2;
            lin[2] += lb2 + lw02 * a0 + lw12 * a1 + lw22 * a2;
        }
    }
}

template <int Channels>
template <int KernelSize>
void A2EspS3Model<Channels>::_layer_forward_k(Layer &L, const float *cond, int num_frames, int begin, int end)
{
    if constexpr (Channels == 3) {
        _layer_forward_3ch(L, cond, num_frames, begin, end);
        return;
    }

    constexpr int K = KernelSize;
    const int D = L.dilation;
    const int base = L.write_pos - num_frames;
    auto tap_base_phys = [&](int taps_back) { return base - taps_back * D; };

    using MatCC = Eigen::Matrix<float, Channels, Channels>;
    using MatCDyn = Eigen::Matrix<float, Channels, Eigen::Dynamic>;
    using VecC = Eigen::Matrix<float, Channels, 1>;
    using RowDyn = Eigen::Matrix<float, 1, Eigen::Dynamic>;

    Eigen::Map<const VecC> conv_b_vec(L.conv_b.data());
    Eigen::Map<const VecC> mixin_vec(L.mixin_w.data());
    Eigen::Map<const MatCC> l1x1_mat(L.l1x1_w.data());
    Eigen::Map<const VecC> l1x1_b_vec(L.l1x1_b.data());

    const int slice = end - begin;
    Eigen::Map<const RowDyn> cond_row(cond + begin, 1, slice);

    Eigen::Map<MatCDyn> ztile(_z.ptr + static_cast<size_t>(begin) * Channels, Channels, slice);
    Eigen::Map<MatCDyn> hsum_block(_head_sum.ptr + static_cast<size_t>(begin) * Channels, Channels, slice);
    Eigen::Map<MatCDyn> lin_block(_layer_in.ptr + static_cast<size_t>(begin) * Channels, Channels, slice);

    ztile.setZero();

    for (int k = 0; k < K; k++) {
        const int tap_base = tap_base_phys(K - 1 - k);
        Eigen::Map<const MatCC> W(&L.conv_w[static_cast<size_t>(k) * Channels * Channels]);
        Eigen::Map<const MatCDyn> input_block(&L.history.ptr[static_cast<size_t>(tap_base) * Channels], Channels,
                                              num_frames);
        ztile.noalias() += W * input_block.middleCols(begin, slice);
    }

    ztile.colwise() += conv_b_vec;
    ztile.noalias() += mixin_vec * cond_row;
    ztile = (ztile.array() < 0.0f).select(ztile.array() * kLeakySlope, ztile.array());
    hsum_block += ztile;
    lin_block.noalias() += l1x1_mat * ztile;
    lin_block.colwise() += l1x1_b_vec;
}

template <int Channels>
void A2EspS3Model<Channels>::run_layer_frames(int layer_idx, const float *cond, int begin, int end)
{
    Layer &L = _layers[layer_idx];
    const int num_frames = _active_num_frames;
    if constexpr (Channels == 3) {
        _layer_forward_3ch(L, cond, num_frames, begin, end);
        return;
    }
    switch (L.kernel_size) {
    case 6:
        _layer_forward_k<6>(L, cond, num_frames, begin, end);
        break;
    case 15:
        _layer_forward_k<15>(L, cond, num_frames, begin, end);
        break;
    default:
        throw std::runtime_error("A2EspS3Model: unexpected kernel_size " + std::to_string(L.kernel_size));
    }
}

template <int Channels>
IRAM_ATTR void A2EspS3Model<Channels>::_head_forward_range(float *output, int num_frames, int begin, int end)
{
    const int base = _head_write_pos - num_frames;
    auto col_of = [&](int f, int k) { return base + f - (kHeadKernelSize - 1 - k); };

    const size_t dot_len = static_cast<size_t>(kHeadKernelSize) * Channels;
    const bool use_dsp = (dot_len == static_cast<size_t>(kHeadKernelSize) * Channels);

    for (int f = begin; f < end; f++) {
        float y = _head_b;
        if (use_dsp) {
            float *gather = _head_gather.ptr;
            for (int k = 0; k < kHeadKernelSize; k++) {
                const int col = col_of(f, k);
                std::memcpy(gather + static_cast<size_t>(k) * Channels,
                            &_head_history.ptr[static_cast<size_t>(col) * Channels],
                            Channels * sizeof(float));
            }
            if (dsps_dotprod_f32(_head_w_packed.data(), gather, &y,
                                 static_cast<int>(dot_len)) != ESP_OK) {
                y = _head_b;
                for (int k = 0; k < kHeadKernelSize; k++) {
                    const int col = col_of(f, k);
                    const float *src = &_head_history.ptr[static_cast<size_t>(col) * Channels];
                    const float *wk = _head_w[k].data();
                    for (int b = 0; b < Channels; b++) {
                        y += wk[b] * src[b];
                    }
                }
            }
        } else {
            for (int k = 0; k < kHeadKernelSize; k++) {
                const int col = col_of(f, k);
                const float *src = &_head_history.ptr[static_cast<size_t>(col) * Channels];
                const float *wk = _head_w[k].data();
                for (int b = 0; b < Channels; b++) {
                    y += wk[b] * src[b];
                }
            }
        }
        output[f] = y * _head_scale;
    }
}

template <int Channels>
void A2EspS3Model<Channels>::run_head_frames(float *output, int begin, int end)
{
    _head_forward_range(output, _active_num_frames, begin, end);
}

template <int Channels>
IRAM_ATTR void A2EspS3Model<Channels>::_head_forward(float *output, int num_frames)
{
    _head_ring_write(num_frames);
    nam::nam_parallel_fn parallel = nam::namb_get_parallel_fn();
    if (parallel && num_frames == 64) {
        FrameJob job{this, -1, nullptr, output};
        run_head_frames(output, 0, 32);
        parallel(32, 64, &job);
        return;
    }
    run_head_frames(output, 0, num_frames);
}

template <int Channels>
void A2EspS3Model<Channels>::_layer_forward(int layer_idx, const float *cond, int num_frames)
{
    Layer &L = _layers[layer_idx];
    _ring_write(L, num_frames);

    nam::nam_parallel_fn parallel = nam::namb_get_parallel_fn();
    if (parallel && num_frames == 64) {
        FrameJob job{this, layer_idx, cond, nullptr};
        run_layer_frames(layer_idx, cond, 0, 32);
        parallel(32, 64, &job);
        return;
    }

    run_layer_frames(layer_idx, cond, 0, num_frames);
}

template <int Channels>
IRAM_ATTR void A2EspS3Model<Channels>::process(NAM_SAMPLE **input, NAM_SAMPLE **output, int num_frames)
{
    if (num_frames > GetMaxBufferSize()) {
        SetMaxBufferSize(num_frames);
    }
    _active_num_frames = num_frames;

    const NAM_SAMPLE *in0 = input[0];
    NAM_SAMPLE *out0 = output[0];

    float *cond = _cond.ptr;
    for (int f = 0; f < num_frames; f++) {
        const float x = static_cast<float>(in0[f]);
        cond[f] = x;
        float *lin = &_layer_in.ptr[static_cast<size_t>(f) * Channels];
        for (int c = 0; c < Channels; c++) {
            lin[c] = _rechannel_w[c] * x;
        }
    }

    std::memset(_head_sum.ptr, 0, static_cast<size_t>(num_frames) * Channels * sizeof(float));

    for (int li = 0; li < kNumLayers; li++) {
        _layer_forward(li, cond, num_frames);
    }

    float *head_out = _head_out.ptr;
    _head_forward(head_out, num_frames);
    for (int f = 0; f < num_frames; f++) {
        out0[f] = static_cast<NAM_SAMPLE>(head_out[f]);
    }
}

} // namespace

struct A2EspS3Config : public ModelConfig
{
    int channels = 0;
    double sample_rate = -1.0;

    std::unique_ptr<DSP> create(std::vector<float> weights, double sampleRate) override
    {
        (void)sampleRate;
        if (channels == 3) {
            return std::make_unique<A2EspS3Model<3>>(std::move(weights), sample_rate);
        }
        if (channels == 8) {
            return std::make_unique<A2EspS3Model<8>>(std::move(weights), sample_rate);
        }
        throw std::runtime_error("A2EspS3Config: unsupported channel count " + std::to_string(channels));
    }
};

std::unique_ptr<ModelConfig> create_a2_esp_s3_config(int channels, double sample_rate)
{
    if (channels != 3 && channels != 8) {
        throw std::runtime_error("create_a2_esp_s3_config: channels must be 3 or 8");
    }
    auto out = std::make_unique<A2EspS3Config>();
    out->channels = channels;
    out->sample_rate = sample_rate;
    return out;
}

} // namespace nam::wavenet::a2_esp_s3