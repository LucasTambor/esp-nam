#include "a2_lite_p4.h"

#include "namb.h"

#include <NAM/dsp.h>
#include <NAM/wavenet/a2_fast.h>

#include <dsps_dotprod.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace nam::wavenet::a2_lite_p4
{

using nam::wavenet::a2_fast::kDilations;
using nam::wavenet::a2_fast::kHeadKernelSize;
using nam::wavenet::a2_fast::kKernelSizes;
using nam::wavenet::a2_fast::kLeakySlope;
using nam::wavenet::a2_fast::kNumLayers;

namespace
{

constexpr int kChannels = 3;
constexpr size_t kL2MemDmaReserveBytes = 24 * 1024;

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
        /* Require MALLOC_CAP_DMA so allocations stay in HP L2MEM (0x4FFxxxxx) and exclude LP RTCRAM/SPM. */
        const uint32_t l2_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT;
        if (heap_caps_get_free_size(l2_caps) >= bytes + kL2MemDmaReserveBytes) {
            ptr = static_cast<float *>(heap_caps_aligned_alloc(16, bytes, l2_caps));
        }
        if (ptr == nullptr) {
            ptr = static_cast<float *>(heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (ptr != nullptr) {
                ESP_LOGW("a2_lite_p4", "SPIRAM fallback for %s (%zu bytes)", tag, bytes);
            }
        }
        if (ptr == nullptr) {
            throw std::runtime_error(std::string("a2_lite_p4: alloc failed for ") + tag);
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

class A2LiteP4Model : public DSP, public A2LiteP4WorkerModel
{
public:
    A2LiteP4Model(std::vector<float> weights, double expected_sample_rate);
    ~A2LiteP4Model() override;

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

        AlignedF32 conv_w;
        std::array<float, kChannels> conv_b{};
        std::array<float, kChannels> mixin_w{};
        std::array<float, kChannels * kChannels> l1x1_w{};
        std::array<float, kChannels> l1x1_b{};

        AlignedF32 history;
        int history_cols = 0;
        int write_pos = 0;
        std::array<float, kChannels> cached_prewarm{};
    };

    std::array<Layer, kNumLayers> _layers;

    std::array<float, kChannels> _rechannel_w{};
    std::array<std::array<float, kChannels>, kHeadKernelSize> _head_w{};
    float _head_b = 0.0f;
    float _head_scale = 1.0f;
    /* +4 floats tail guard for dsps_dotprod_f32_arp4 software-pipelined prefetch. */
    alignas(16) std::array<float, static_cast<size_t>(kHeadKernelSize) * kChannels + 4> _head_w_packed{};

    AlignedF32 _head_history;
    int _head_history_cols = 0;
    int _head_write_pos = 0;
    std::array<float, kChannels> _cached_head_prewarm{};
    bool _has_prewarm_cache = false;

    AlignedF32 _layer_in;
    AlignedF32 _head_sum;
    AlignedF32 _z;
    AlignedF32 _cond;
    AlignedF32 _head_out;

    int _prewarm_samples = 0;
    int _active_num_frames = 0;

    void _load_weights(std::vector<float> &weights);
    void _ring_write(Layer &L, int num_frames);
    void _head_ring_write(int num_frames);
    void _layer_forward(int layer_idx, const float *cond, int num_frames);
    void _layer_forward_3ch(Layer &L, const float *cond, int num_frames, int begin, int end);
    void _head_forward(float *output, int num_frames);
    void _head_forward_range(float *output, int num_frames, int begin, int end);
};

A2LiteP4Model::A2LiteP4Model(std::vector<float> weights, double expected_sample_rate)
    : DSP(/*in_channels=*/1, /*out_channels=*/1, expected_sample_rate)
{
    for (int i = 0; i < kNumLayers; i++) {
        _layers[i].kernel_size = kKernelSizes[i];
        _layers[i].dilation = kDilations[i];
        _layers[i].max_lookback = (kKernelSizes[i] - 1) * kDilations[i];
        _layers[i].conv_w.alloc(static_cast<size_t>(kKernelSizes[i]) * kChannels * kChannels, "conv_w");
    }

    _load_weights(weights);

    int prewarm = 1;
    for (int i = 0; i < kNumLayers; i++) {
        prewarm += _layers[i].max_lookback;
    }
    prewarm += kHeadKernelSize - 1;
    _prewarm_samples = prewarm;

    _head_w_packed.fill(0.0f);
    for (int k = 0; k < kHeadKernelSize; k++) {
        for (int j = 0; j < kChannels; j++) {
            _head_w_packed[static_cast<size_t>(k) * kChannels + j] = _head_w[k][j];
        }
    }
}

A2LiteP4Model::~A2LiteP4Model()
{
    for (auto &L : _layers) {
        L.conv_w.free_ptr();
        L.history.free_ptr();
    }
    _head_history.free_ptr();
    _layer_in.free_ptr();
    _head_sum.free_ptr();
    _z.free_ptr();
    _cond.free_ptr();
    _head_out.free_ptr();
}

void A2LiteP4Model::_load_weights(std::vector<float> &weights)
{
    auto it = weights.begin();
    const auto end = weights.end();

    auto take = [&]() -> float {
        if (it == end) {
            throw std::runtime_error("A2LiteP4Model: weight stream exhausted");
        }
        return *it++;
    };

    for (int i = 0; i < kChannels; i++) {
        _rechannel_w[i] = take();
    }

    for (int li = 0; li < kNumLayers; li++) {
        Layer &L = _layers[li];
        const int K = L.kernel_size;

        for (int i = 0; i < kChannels; i++) {
            for (int j = 0; j < kChannels; j++) {
                for (int k = 0; k < K; k++) {
                    L.conv_w.ptr[static_cast<size_t>(k) * kChannels * kChannels + j * kChannels + i] = take();
                }
            }
        }
        for (int i = 0; i < kChannels; i++) {
            L.conv_b[i] = take();
        }

        for (int i = 0; i < kChannels; i++) {
            L.mixin_w[i] = take();
        }

        for (int i = 0; i < kChannels; i++) {
            for (int j = 0; j < kChannels; j++) {
                L.l1x1_w[j * kChannels + i] = take();
            }
        }
        for (int i = 0; i < kChannels; i++) {
            L.l1x1_b[i] = take();
        }
    }

    for (int j = 0; j < kChannels; j++) {
        for (int k = 0; k < kHeadKernelSize; k++) {
            _head_w[k][j] = take();
        }
    }
    _head_b = take();
    _head_scale = take();

    if (it != end) {
        std::stringstream ss;
        ss << "A2LiteP4Model: weight stream has " << std::distance(it, end) << " trailing values";
        throw std::runtime_error(ss.str());
    }
}

void A2LiteP4Model::SetMaxBufferSize(int maxBufferSize)
{
    if (maxBufferSize == GetMaxBufferSize() && _cond.ptr != nullptr) {
        return;
    }
    DSP::SetMaxBufferSize(maxBufferSize);

    _layer_in.alloc(static_cast<size_t>(kChannels) * maxBufferSize, "layer_in");
    _head_sum.alloc(static_cast<size_t>(kChannels) * maxBufferSize, "head_sum");
    _z.alloc(static_cast<size_t>(kChannels) * maxBufferSize, "z");
    _cond.alloc(static_cast<size_t>(maxBufferSize), "cond");
    _head_out.alloc(static_cast<size_t>(maxBufferSize), "head_out");

    for (auto &L : _layers) {
        L.history_cols = L.max_lookback + 2 * maxBufferSize;
        L.history.alloc(static_cast<size_t>(kChannels) * L.history_cols, "layer_history");
        L.write_pos = L.max_lookback;
    }

    const int head_lookback = kHeadKernelSize - 1;
    _head_history_cols = head_lookback + 2 * maxBufferSize;
    /* +4 floats tail guard for dsps_dotprod_f32_arp4 software-pipelined prefetch. */
    _head_history.alloc(static_cast<size_t>(kChannels) * _head_history_cols + 4, "head_history");
    _head_write_pos = head_lookback;
}

void A2LiteP4Model::prewarm()
{
    if (_has_prewarm_cache) {
        for (auto &L : _layers) {
            for (int col = 0; col < L.history_cols; col++) {
                std::memcpy(L.history.ptr + static_cast<size_t>(col) * kChannels, L.cached_prewarm.data(),
                            kChannels * sizeof(float));
            }
            L.write_pos = L.max_lookback;
        }
        for (int col = 0; col < _head_history_cols; col++) {
            std::memcpy(_head_history.ptr + static_cast<size_t>(col) * kChannels, _cached_head_prewarm.data(),
                        kChannels * sizeof(float));
        }
        _head_write_pos = kHeadKernelSize - 1;
        return;
    }

    DSP::prewarm();

    for (auto &L : _layers) {
        const int last_col = L.write_pos - 1;
        std::memcpy(L.cached_prewarm.data(), L.history.ptr + static_cast<size_t>(last_col) * kChannels,
                    kChannels * sizeof(float));
    }
    const int last_head_col = _head_write_pos - 1;
    std::memcpy(_cached_head_prewarm.data(), _head_history.ptr + static_cast<size_t>(last_head_col) * kChannels,
                kChannels * sizeof(float));
    _has_prewarm_cache = true;
}

IRAM_ATTR void A2LiteP4Model::_ring_write(Layer &L, int num_frames)
{
    if (L.write_pos + num_frames > L.history_cols) {
        const int keep = L.max_lookback;
        std::memmove(L.history.ptr, L.history.ptr + static_cast<size_t>(L.write_pos - keep) * kChannels,
                     static_cast<size_t>(keep) * kChannels * sizeof(float));
        L.write_pos = keep;
    }
    std::memcpy(L.history.ptr + static_cast<size_t>(L.write_pos) * kChannels, _layer_in.ptr,
                static_cast<size_t>(num_frames) * kChannels * sizeof(float));
    L.write_pos += num_frames;
}

IRAM_ATTR void A2LiteP4Model::_head_ring_write(int num_frames)
{
    const int keep = kHeadKernelSize - 1;
    if (_head_write_pos + num_frames > _head_history_cols) {
        std::memmove(_head_history.ptr, _head_history.ptr + static_cast<size_t>(_head_write_pos - keep) * kChannels,
                     static_cast<size_t>(keep) * kChannels * sizeof(float));
        _head_write_pos = keep;
    }
    std::memcpy(_head_history.ptr + static_cast<size_t>(_head_write_pos) * kChannels, _head_sum.ptr,
                static_cast<size_t>(num_frames) * kChannels * sizeof(float));
    _head_write_pos += num_frames;
}

IRAM_ATTR void A2LiteP4Model::_layer_forward_3ch(Layer &L, const float *cond, int num_frames, int begin, int end)
{
    const int Ksz = L.kernel_size;
    const int D = L.dilation;
    const int base = L.write_pos - num_frames;
    const float *__restrict hist = L.history.ptr;
    const float *__restrict cw_all = L.conv_w.ptr;
    float *__restrict z = _z.ptr;
    float *__restrict hsum_base = _head_sum.ptr;
    float *__restrict lin_base = _layer_in.ptr;

    {
        const float *wk = cw_all;
        const int tap_base = base - (Ksz - 1) * D;
        const float w0 = wk[0], w1 = wk[1], w2 = wk[2];
        const float w3 = wk[3], w4 = wk[4], w5 = wk[5];
        const float w6 = wk[6], w7 = wk[7], w8 = wk[8];
        const float cb0 = L.conv_b[0], cb1 = L.conv_b[1], cb2 = L.conv_b[2];
        for (int f = begin; f < end; f++) {
            const float *src = hist + static_cast<size_t>(tap_base + f) * 3;
            const float s0 = src[0], s1 = src[1], s2 = src[2];
            float *zf = z + static_cast<size_t>(f) * 3;
            zf[0] = cb0 + w0 * s0 + w3 * s1 + w6 * s2;
            zf[1] = cb1 + w1 * s0 + w4 * s1 + w7 * s2;
            zf[2] = cb2 + w2 * s0 + w5 * s1 + w8 * s2;
        }
    }

    for (int k = 1; k < Ksz - 1; k++) {
        const float *wk = cw_all + static_cast<size_t>(k) * 9;
        const int tap_base = base - (Ksz - 1 - k) * D;
        const float w0 = wk[0], w1 = wk[1], w2 = wk[2];
        const float w3 = wk[3], w4 = wk[4], w5 = wk[5];
        const float w6 = wk[6], w7 = wk[7], w8 = wk[8];
        for (int f = begin; f < end; f++) {
            const float *src = hist + static_cast<size_t>(tap_base + f) * 3;
            const float s0 = src[0], s1 = src[1], s2 = src[2];
            float *zf = z + static_cast<size_t>(f) * 3;
            zf[0] += w0 * s0 + w3 * s1 + w6 * s2;
            zf[1] += w1 * s0 + w4 * s1 + w7 * s2;
            zf[2] += w2 * s0 + w5 * s1 + w8 * s2;
        }
    }

    const float *wk_last = cw_all + static_cast<size_t>(Ksz - 1) * 9;
    const float cw0 = wk_last[0], cw1 = wk_last[1], cw2 = wk_last[2];
    const float cw3 = wk_last[3], cw4 = wk_last[4], cw5 = wk_last[5];
    const float cw6 = wk_last[6], cw7 = wk_last[7], cw8 = wk_last[8];
    const float mw0 = L.mixin_w[0], mw1 = L.mixin_w[1], mw2 = L.mixin_w[2];
    const float lw00 = L.l1x1_w[0], lw01 = L.l1x1_w[1], lw02 = L.l1x1_w[2];
    const float lw10 = L.l1x1_w[3], lw11 = L.l1x1_w[4], lw12 = L.l1x1_w[5];
    const float lw20 = L.l1x1_w[6], lw21 = L.l1x1_w[7], lw22 = L.l1x1_w[8];
    const float lb0 = L.l1x1_b[0], lb1 = L.l1x1_b[1], lb2 = L.l1x1_b[2];

    for (int f = begin; f < end; f++) {
        const float *src = hist + static_cast<size_t>(base + f) * 3;
        const float s0 = src[0], s1 = src[1], s2 = src[2];
        const float *zf_mem = z + static_cast<size_t>(f) * 3;
        const float cf = cond[f];
        float a0 = zf_mem[0] + cw0 * s0 + cw3 * s1 + cw6 * s2 + mw0 * cf;
        float a1 = zf_mem[1] + cw1 * s0 + cw4 * s1 + cw7 * s2 + mw1 * cf;
        float a2 = zf_mem[2] + cw2 * s0 + cw5 * s1 + cw8 * s2 + mw2 * cf;
        a0 = (a0 >= 0.0f) ? a0 : a0 * kLeakySlope;
        a1 = (a1 >= 0.0f) ? a1 : a1 * kLeakySlope;
        a2 = (a2 >= 0.0f) ? a2 : a2 * kLeakySlope;
        float *hsum = hsum_base + static_cast<size_t>(f) * 3;
        hsum[0] += a0;
        hsum[1] += a1;
        hsum[2] += a2;
        float *lin = lin_base + static_cast<size_t>(f) * 3;
        lin[0] += lb0 + lw00 * a0 + lw10 * a1 + lw20 * a2;
        lin[1] += lb1 + lw01 * a0 + lw11 * a1 + lw21 * a2;
        lin[2] += lb2 + lw02 * a0 + lw12 * a1 + lw22 * a2;
    }
}

IRAM_ATTR void A2LiteP4Model::run_layer_frames(int layer_idx, const float *cond, int begin, int end)
{
    _layer_forward_3ch(_layers[layer_idx], cond, _active_num_frames, begin, end);
}

IRAM_ATTR void A2LiteP4Model::_head_forward_range(float *output, int num_frames, int begin, int end)
{
    const int base = _head_write_pos - num_frames;
    constexpr int dot_len = kHeadKernelSize * kChannels;
    const float *__restrict w_packed = _head_w_packed.data();
    const float *__restrict h_hist = _head_history.ptr;
    const float hb = _head_b;
    const float hscale = _head_scale;

    for (int f = begin; f < end; f++) {
        const float *window = h_hist + static_cast<size_t>(base + f - (kHeadKernelSize - 1)) * kChannels;
        float dot = 0.0f;
        (void)dsps_dotprod_f32(w_packed, window, &dot, dot_len);
        output[f] = (hb + dot) * hscale;
    }
}

IRAM_ATTR void A2LiteP4Model::run_head_frames(float *output, int begin, int end)
{
    _head_forward_range(output, _active_num_frames, begin, end);
}

IRAM_ATTR void A2LiteP4Model::_head_forward(float *output, int num_frames)
{
    _head_ring_write(num_frames);
    nam::nam_parallel_fn parallel = nam::namb_get_parallel_fn();
    if (parallel && num_frames == 64) {
        FrameJob job{this, -1, nullptr, output};
        parallel(0, 64, &job);
        return;
    }
    run_head_frames(output, 0, num_frames);
}

IRAM_ATTR void A2LiteP4Model::_layer_forward(int layer_idx, const float *cond, int num_frames)
{
    Layer &L = _layers[layer_idx];
    _ring_write(L, num_frames);

    nam::nam_parallel_fn parallel = nam::namb_get_parallel_fn();
    if (parallel && num_frames == 64) {
        FrameJob job{this, layer_idx, cond, nullptr};
        parallel(0, 64, &job);
        return;
    }

    run_layer_frames(layer_idx, cond, 0, num_frames);
}

IRAM_ATTR void A2LiteP4Model::process(NAM_SAMPLE **input, NAM_SAMPLE **output, int num_frames)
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
        float *lin = &_layer_in.ptr[static_cast<size_t>(f) * kChannels];
        for (int c = 0; c < kChannels; c++) {
            lin[c] = _rechannel_w[c] * x;
        }
    }

    std::memset(_head_sum.ptr, 0, static_cast<size_t>(num_frames) * kChannels * sizeof(float));

    for (int li = 0; li < kNumLayers; li++) {
        _layer_forward(li, cond, num_frames);
    }

    float *head_out = _head_out.ptr;
    _head_forward(head_out, num_frames);
    for (int f = 0; f < num_frames; f++) {
        out0[f] = static_cast<NAM_SAMPLE>(head_out[f]);
    }
}

struct A2LiteP4Config : public ModelConfig
{
    double sample_rate = -1.0;

    std::unique_ptr<DSP> create(std::vector<float> weights, double sampleRate) override
    {
        (void)sampleRate;
        return std::make_unique<A2LiteP4Model>(std::move(weights), sample_rate);
    }
};

} // namespace

std::unique_ptr<ModelConfig> create_a2_lite_p4_config(double sample_rate)
{
    auto out = std::make_unique<A2LiteP4Config>();
    out->sample_rate = sample_rate;
    return out;
}

} // namespace nam::wavenet::a2_lite_p4
