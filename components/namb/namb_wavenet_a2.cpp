#include "namb_wavenet_a2.h"

#include "namb.h"

#include <NAM/activations.h>
#include <NAM/dsp.h>
#include <NAM/model_config.h>
#include <NAM/wavenet/a2_fast.h>
#include <NAM/wavenet/model.h>

#include "a2_lite_p4.h"
#include <namb/binary_parser_registry.h>
#include <namb/namb_format.h>

#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>

using namespace nam::namb;

namespace
{

nam::activations::ActivationConfig read_activation_config(BinaryReader &r)
{
    nam::activations::ActivationConfig config;
    config.type = static_cast<nam::activations::ActivationType>(r.read_u8());
    uint8_t param_count = r.read_u8();

    switch (config.type) {
    case nam::activations::ActivationType::LeakyReLU:
        if (param_count >= 1) {
            config.negative_slope = r.read_f32();
            for (uint8_t i = 1; i < param_count; i++) {
                r.read_f32();
            }
        }
        break;
    case nam::activations::ActivationType::PReLU:
        if (param_count == 1) {
            config.negative_slope = r.read_f32();
        } else if (param_count > 1) {
            std::vector<float> slopes;
            slopes.reserve(param_count);
            for (uint8_t i = 0; i < param_count; i++) {
                slopes.push_back(r.read_f32());
            }
            config.negative_slopes = std::move(slopes);
        }
        break;
    case nam::activations::ActivationType::LeakyHardtanh:
        if (param_count >= 4) {
            config.min_val = r.read_f32();
            config.max_val = r.read_f32();
            config.min_slope = r.read_f32();
            config.max_slope = r.read_f32();
            for (uint8_t i = 4; i < param_count; i++) {
                r.read_f32();
            }
        } else {
            for (uint8_t i = 0; i < param_count; i++) {
                r.read_f32();
            }
        }
        break;
    default:
        for (uint8_t i = 0; i < param_count; i++) {
            r.read_f32();
        }
        break;
    }
    return config;
}

nam::wavenet::_FiLMParams read_film_params(BinaryReader &r)
{
    uint8_t flags = r.read_u8();
    r.read_u8();
    uint16_t groups = r.read_u16();
    bool active = (flags & 0x01) != 0;
    bool shift = (flags & 0x02) != 0;
    return nam::wavenet::_FiLMParams(active, shift, groups);
}

struct ParsedMetadata {
    uint8_t version_major = 0;
    uint8_t version_minor = 0;
    uint8_t version_patch = 0;
    uint8_t meta_flags = 0;
    double sample_rate = -1.0;
    double loudness = 0.0;
    double input_level = 0.0;
    double output_level = 0.0;
};

ParsedMetadata read_metadata_block(BinaryReader &r)
{
    ParsedMetadata m;
    m.version_major = r.read_u8();
    m.version_minor = r.read_u8();
    m.version_patch = r.read_u8();
    m.meta_flags = r.read_u8();
    m.sample_rate = r.read_f64();
    m.loudness = r.read_f64();
    m.input_level = r.read_f64();
    m.output_level = r.read_f64();
    r.skip(12);
    return m;
}

nam::ModelMetadata to_model_metadata(const ParsedMetadata &pm)
{
    nam::ModelMetadata meta;
    meta.version = std::to_string(pm.version_major) + "." + std::to_string(pm.version_minor) + "." +
                   std::to_string(pm.version_patch);
    meta.sample_rate = pm.sample_rate;
    if (pm.meta_flags & META_HAS_LOUDNESS) {
        meta.loudness = pm.loudness;
    }
    if (pm.meta_flags & META_HAS_INPUT_LEVEL) {
        meta.input_level = pm.input_level;
    }
    if (pm.meta_flags & META_HAS_OUTPUT_LEVEL) {
        meta.output_level = pm.output_level;
    }
    return meta;
}

bool film_inactive(const nam::wavenet::_FiLMParams &p)
{
    return !p.active;
}

bool is_a2_wavenet_config(const nam::wavenet::WaveNetConfig &wc, int *channels)
{
    using nam::wavenet::a2_fast::kDilations;
    using nam::wavenet::a2_fast::kHeadKernelSize;
    using nam::wavenet::a2_fast::kKernelSizes;
    using nam::wavenet::a2_fast::kLeakySlope;
    using nam::wavenet::a2_fast::kNumLayers;

    if (wc.in_channels != 1 || wc.with_head || wc.condition_dsp) {
        return false;
    }
    if (wc.layer_array_params.size() != 1) {
        return false;
    }
    const auto &la = wc.layer_array_params[0];
    if (la.input_size != 1 || la.condition_size != 1) {
        return false;
    }
    if (la.channels != la.bottleneck) {
        return false;
    }
    if (la.channels != 3 && la.channels != 8) {
        return false;
    }
    if (static_cast<int>(la.kernel_sizes.size()) != kNumLayers ||
        static_cast<int>(la.dilations.size()) != kNumLayers ||
        static_cast<int>(la.activation_configs.size()) != kNumLayers ||
        static_cast<int>(la.gating_modes.size()) != kNumLayers) {
        return false;
    }
    for (int i = 0; i < kNumLayers; i++) {
        if (la.kernel_sizes[i] != kKernelSizes[i] || la.dilations[i] != kDilations[i]) {
            return false;
        }
        if (la.activation_configs[i].type != nam::activations::ActivationType::LeakyReLU) {
            return false;
        }
        if (!la.activation_configs[i].negative_slope.has_value() ||
            std::fabs(la.activation_configs[i].negative_slope.value() - kLeakySlope) > 1e-7f) {
            return false;
        }
        if (la.gating_modes[i] != nam::wavenet::GatingMode::NONE) {
            return false;
        }
    }
    if (!la.layer1x1_params.active || la.layer1x1_params.groups != 1) {
        return false;
    }
    if (la.head1x1_params.active) {
        return false;
    }
    if (la.head_size != 1 || la.head_kernel_size != kHeadKernelSize || la.head_dilation != 1 || !la.head_bias) {
        return false;
    }
    if (la.groups_input != 1 || la.groups_input_mixin != 1) {
        return false;
    }
    if (!film_inactive(la.conv_pre_film_params) || !film_inactive(la.conv_post_film_params) ||
        !film_inactive(la.input_mixin_pre_film_params) || !film_inactive(la.input_mixin_post_film_params) ||
        !film_inactive(la.activation_pre_film_params) || !film_inactive(la.activation_post_film_params) ||
        !film_inactive(la._layer1x1_post_film_params) || !film_inactive(la.head1x1_post_film_params)) {
        return false;
    }
    if (channels) {
        *channels = la.channels;
    }
    return true;
}

std::unique_ptr<nam::ModelConfig> load_model(BinaryReader &r, const float *&weights, size_t &weight_count,
                                               const nam::ModelMetadata &meta);

std::unique_ptr<nam::ModelConfig> load_wavenet_a2(BinaryReader &r, const float *&weights, size_t &weight_count,
                                                    const nam::ModelMetadata &meta)
{
    auto wc = std::make_unique<nam::wavenet::WaveNetConfig>();
    wc->in_channels = r.read_u8();
    uint8_t has_head = r.read_u8();
    uint8_t num_layer_arrays = r.read_u8();
    uint8_t has_condition_dsp = r.read_u8();
    wc->with_head = (has_head != 0);

    if (has_condition_dsp) {
        uint32_t cdsp_weight_count = r.read_u32();
        ParsedMetadata cdsp_pm = read_metadata_block(r);
        nam::ModelMetadata cdsp_meta = to_model_metadata(cdsp_pm);
        const float *cdsp_weights = weights;
        size_t cdsp_wc = cdsp_weight_count;
        auto cdsp_config = load_model(r, cdsp_weights, cdsp_wc, cdsp_meta);
        std::vector<float> cdsp_weight_vec(weights, weights + cdsp_weight_count);
        wc->condition_dsp = nam::create_dsp(std::move(cdsp_config), std::move(cdsp_weight_vec), cdsp_meta);
        weights += cdsp_weight_count;
        weight_count -= cdsp_weight_count;
    }

    for (int la = 0; la < num_layer_arrays; la++) {
        uint16_t input_size = r.read_u16();
        uint16_t condition_size = r.read_u16();
        uint16_t head_size = r.read_u16();
        uint16_t la_channels = r.read_u16();
        uint16_t bottleneck = r.read_u16();
        uint16_t head_kernel_size_raw = r.read_u16();
        int head_kernel_size = (head_kernel_size_raw == 0) ? 1 : static_cast<int>(head_kernel_size_raw);

        bool head_bias = r.read_u8() != 0;
        uint8_t num_dilations = r.read_u8();
        uint16_t groups_input = r.read_u16();
        uint16_t groups_input_mixin = r.read_u16();

        bool layer1x1_active = r.read_u8() != 0;
        uint16_t layer1x1_groups = r.read_u16();
        r.read_u8();

        bool head1x1_active = r.read_u8() != 0;
        uint16_t head1x1_out_channels = r.read_u16();
        uint16_t head1x1_groups = r.read_u16();
        r.read_u8();

        nam::wavenet::_FiLMParams conv_pre_film = read_film_params(r);
        nam::wavenet::_FiLMParams conv_post_film = read_film_params(r);
        nam::wavenet::_FiLMParams input_mixin_pre_film = read_film_params(r);
        nam::wavenet::_FiLMParams input_mixin_post_film = read_film_params(r);
        nam::wavenet::_FiLMParams activation_pre_film = read_film_params(r);
        nam::wavenet::_FiLMParams activation_post_film = read_film_params(r);
        nam::wavenet::_FiLMParams layer1x1_post_film = read_film_params(r);
        nam::wavenet::_FiLMParams head1x1_post_film = read_film_params(r);

        std::vector<int> dilations;
        dilations.reserve(num_dilations);
        for (int i = 0; i < num_dilations; i++) {
            dilations.push_back(r.read_i32());
        }

        std::vector<int> kernel_sizes;
        kernel_sizes.reserve(num_dilations);
        for (int i = 0; i < num_dilations; i++) {
            kernel_sizes.push_back(r.read_u16());
        }

        std::vector<nam::activations::ActivationConfig> activation_configs;
        activation_configs.reserve(num_dilations);
        for (int i = 0; i < num_dilations; i++) {
            activation_configs.push_back(read_activation_config(r));
        }

        std::vector<nam::wavenet::GatingMode> gating_modes;
        gating_modes.reserve(num_dilations);
        for (int i = 0; i < num_dilations; i++) {
            uint8_t gm = r.read_u8();
            switch (gm) {
            case GATING_GATED:
                gating_modes.push_back(nam::wavenet::GatingMode::GATED);
                break;
            case GATING_BLENDED:
                gating_modes.push_back(nam::wavenet::GatingMode::BLENDED);
                break;
            default:
                gating_modes.push_back(nam::wavenet::GatingMode::NONE);
                break;
            }
        }

        std::vector<nam::activations::ActivationConfig> secondary_activation_configs;
        secondary_activation_configs.reserve(num_dilations);
        for (int i = 0; i < num_dilations; i++) {
            secondary_activation_configs.push_back(read_activation_config(r));
        }

        nam::wavenet::Layer1x1Params layer1x1_params(layer1x1_active, layer1x1_groups);
        nam::wavenet::Head1x1Params head1x1_params(head1x1_active, head1x1_out_channels, head1x1_groups);

        wc->layer_array_params.emplace_back(
            static_cast<int>(input_size), static_cast<int>(condition_size), static_cast<int>(head_size), 1,
            head_kernel_size, static_cast<int>(la_channels), static_cast<int>(bottleneck), std::move(kernel_sizes),
            std::move(dilations), std::move(activation_configs), std::move(gating_modes), head_bias,
            static_cast<int>(groups_input), static_cast<int>(groups_input_mixin), layer1x1_params, head1x1_params,
            std::move(secondary_activation_configs), conv_pre_film, conv_post_film, input_mixin_pre_film,
            input_mixin_post_film, activation_pre_film, activation_post_film, layer1x1_post_film,
            head1x1_post_film);
    }

    wc->head_scale = 0.0f;

    int a2_channels = 0;
    if (is_a2_wavenet_config(*wc, &a2_channels) && a2_channels == 3) {
        (void)meta;
        return nam::wavenet::a2_lite_p4::create_a2_lite_p4_config(-1.0);
    }
    return wc;
}

std::unique_ptr<nam::ModelConfig> load_model(BinaryReader &r, const float *&weights, size_t &weight_count,
                                               const nam::ModelMetadata &meta)
{
    uint8_t arch = r.read_u8();
    r.read_u8();
    r.read_u16();
    return BinaryConfigParserRegistry::instance().parse(arch, r, weights, weight_count, meta);
}

} // namespace

void namb_register_a2_wavenet_parser(void)
{
    BinaryConfigParserRegistry::instance().registerParser(ARCH_WAVENET, load_wavenet_a2);
}
