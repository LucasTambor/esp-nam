#include "nam_riscv_internal.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace nam_riscv_detail {

namespace {

struct JsonSpan {
    const char *p = nullptr;
    const char *end = nullptr;

    bool valid() const { return p != nullptr && end != nullptr && p < end; }
};

static void skip_ws(const char *&p, const char *end)
{
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) {
        ++p;
    }
}

static bool parse_string(const char *&p, const char *end, std::string *out)
{
    skip_ws(p, end);
    if (p >= end || *p != '"') {
        return false;
    }
    ++p;
    if (out != nullptr) {
        out->clear();
    }
    while (p < end) {
        const char ch = *p++;
        if (ch == '"') {
            return true;
        }
        if (ch == '\\') {
            if (p >= end) {
                return false;
            }
            const char esc = *p++;
            if (out != nullptr) {
                switch (esc) {
                case '"':
                case '\\':
                case '/':
                    out->push_back(esc);
                    break;
                case 'b':
                    out->push_back('\b');
                    break;
                case 'f':
                    out->push_back('\f');
                    break;
                case 'n':
                    out->push_back('\n');
                    break;
                case 'r':
                    out->push_back('\r');
                    break;
                case 't':
                    out->push_back('\t');
                    break;
                case 'u':
                    if (end - p < 4) {
                        return false;
                    }
                    p += 4;
                    out->push_back('?');
                    break;
                default:
                    out->push_back(esc);
                    break;
                }
            } else if (esc == 'u') {
                if (end - p < 4) {
                    return false;
                }
                p += 4;
            }
        } else if (out != nullptr) {
            out->push_back(ch);
        }
    }
    return false;
}

static bool skip_value(const char *&p, const char *end, JsonSpan *out_span = nullptr)
{
    skip_ws(p, end);
    if (p >= end) {
        return false;
    }
    const char *start = p;
    const char c = *p;

    if (c == '"') {
        if (!parse_string(p, end, nullptr)) {
            return false;
        }
    } else if (c == '{' || c == '[') {
        const char open = c;
        const char close = (c == '{') ? '}' : ']';
        int depth = 1;
        ++p;
        while (p < end && depth > 0) {
            const char ch = *p;
            if (ch == '"') {
                if (!parse_string(p, end, nullptr)) {
                    return false;
                }
                continue;
            }
            if (ch == open) {
                ++depth;
            } else if (ch == close) {
                --depth;
            }
            ++p;
        }
        if (depth != 0) {
            return false;
        }
    } else if (c == 't') {
        if (end - p < 4 || std::memcmp(p, "true", 4) != 0) {
            return false;
        }
        p += 4;
    } else if (c == 'f') {
        if (end - p < 5 || std::memcmp(p, "false", 5) != 0) {
            return false;
        }
        p += 5;
    } else if (c == 'n') {
        if (end - p < 4 || std::memcmp(p, "null", 4) != 0) {
            return false;
        }
        p += 4;
    } else if (c == '-' || (c >= '0' && c <= '9')) {
        char *num_end = nullptr;
        (void)std::strtod(p, &num_end);
        if (num_end == p || num_end > end) {
            return false;
        }
        p = num_end;
    } else {
        return false;
    }

    if (out_span != nullptr) {
        out_span->p = start;
        out_span->end = p;
    }
    return true;
}

static bool is_null_span(const JsonSpan &sp)
{
    if (!sp.valid()) {
        return true;
    }
    const char *p = sp.p;
    skip_ws(p, sp.end);
    return (sp.end - p >= 4) && std::memcmp(p, "null", 4) == 0;
}

static bool parse_bool_span(const JsonSpan &sp, bool *out)
{
    if (!sp.valid()) {
        return false;
    }
    const char *p = sp.p;
    skip_ws(p, sp.end);
    if (sp.end - p >= 4 && std::memcmp(p, "true", 4) == 0) {
        *out = true;
        return true;
    }
    if (sp.end - p >= 5 && std::memcmp(p, "false", 5) == 0) {
        *out = false;
        return true;
    }
    return false;
}

static bool parse_double_span(const JsonSpan &sp, double *out)
{
    if (!sp.valid()) {
        return false;
    }
    const char *p = sp.p;
    skip_ws(p, sp.end);
    char *num_end = nullptr;
    const double v = std::strtod(p, &num_end);
    if (num_end == p || num_end > sp.end || !std::isfinite(v)) {
        return false;
    }
    *out = v;
    return true;
}

static bool parse_int_span(const JsonSpan &sp, int *out)
{
    if (!sp.valid()) {
        return false;
    }
    const char *p = sp.p;
    skip_ws(p, sp.end);
    char *num_end = nullptr;
    const long v = std::strtol(p, &num_end, 10);
    if (num_end == p || num_end > sp.end) {
        return false;
    }
    const char *tail = num_end;
    skip_ws(tail, sp.end);
    if (tail != sp.end) {
        return false;
    }
    *out = static_cast<int>(v);
    return true;
}

static bool parse_string_span(const JsonSpan &sp, std::string *out)
{
    if (!sp.valid()) {
        return false;
    }
    const char *p = sp.p;
    return parse_string(p, sp.end, out);
}

template <typename Fn>
static bool for_each_object_member(const JsonSpan &obj, Fn &&fn)
{
    if (!obj.valid()) {
        return false;
    }
    const char *p = obj.p;
    skip_ws(p, obj.end);
    if (p >= obj.end || *p != '{') {
        return false;
    }
    ++p;
    skip_ws(p, obj.end);
    if (p < obj.end && *p == '}') {
        return true;
    }

    std::string key;
    while (p < obj.end) {
        if (!parse_string(p, obj.end, &key)) {
            return false;
        }
        skip_ws(p, obj.end);
        if (p >= obj.end || *p != ':') {
            return false;
        }
        ++p;
        JsonSpan val;
        if (!skip_value(p, obj.end, &val)) {
            return false;
        }
        if (!fn(key, val)) {
            return false;
        }
        skip_ws(p, obj.end);
        if (p < obj.end && *p == ',') {
            ++p;
            continue;
        }
        if (p < obj.end && *p == '}') {
            return true;
        }
        return false;
    }
    return false;
}

template <typename Fn>
static bool for_each_array_element(const JsonSpan &arr, Fn &&fn)
{
    if (!arr.valid()) {
        return false;
    }
    const char *p = arr.p;
    skip_ws(p, arr.end);
    if (p >= arr.end || *p != '[') {
        return false;
    }
    ++p;
    skip_ws(p, arr.end);
    if (p < arr.end && *p == ']') {
        return true;
    }

    size_t idx = 0;
    while (p < arr.end) {
        JsonSpan elem;
        if (!skip_value(p, arr.end, &elem)) {
            return false;
        }
        if (!fn(idx++, elem)) {
            return false;
        }
        skip_ws(p, arr.end);
        if (p < arr.end && *p == ',') {
            ++p;
            continue;
        }
        if (p < arr.end && *p == ']') {
            return true;
        }
        return false;
    }
    return false;
}

/* Stream float array directly via strtof with zero AST allocations. */
static bool stream_float_array(const JsonSpan &arr, bool store_values, std::vector<float> *out, uint32_t *out_count)
{
    if (!arr.valid()) {
        return false;
    }
    const char *p = arr.p;
    skip_ws(p, arr.end);
    if (p >= arr.end || *p != '[') {
        return false;
    }
    ++p;
    skip_ws(p, arr.end);
    if (p < arr.end && *p == ']') {
        if (out_count != nullptr) {
            *out_count = 0;
        }
        return true;
    }

    uint32_t count = 0;
    while (p < arr.end) {
        skip_ws(p, arr.end);
        char *num_end = nullptr;
        const float v = std::strtof(p, &num_end);
        if (num_end == p || num_end > arr.end || !std::isfinite(v)) {
            return false;
        }
        if (store_values && out != nullptr) {
            out->push_back(v);
        }
        ++count;
        p = num_end;
        skip_ws(p, arr.end);
        if (p < arr.end && *p == ',') {
            ++p;
            continue;
        }
        if (p < arr.end && *p == ']') {
            if (out_count != nullptr) {
                *out_count = count;
            }
            return true;
        }
        return false;
    }
    return false;
}

static bool verify_semver_supported(const std::string &ver)
{
    int major = -1, minor = -1, patch = -1;
    char tail = '\0';
    if (std::sscanf(ver.c_str(), "%d.%d.%d%c", &major, &minor, &patch, &tail) != 3) {
        return false;
    }
    return major == 0 && minor >= 5 && minor <= 8 && patch >= 0;
}

static bool check_leaky_relu_001(const JsonSpan &act_span)
{
    std::string s;
    if (parse_string_span(act_span, &s)) {
        return s == "LeakyReLU";
    }
    std::string type;
    double slope = 0.01;
    bool ok = for_each_object_member(act_span, [&](const std::string &k, const JsonSpan &v) {
        if (k == "type") {
            return parse_string_span(v, &type);
        }
        if (k == "negative_slope") {
            return parse_double_span(v, &slope);
        }
        return true;
    });
    return ok && type == "LeakyReLU" && std::fabs(slope - static_cast<double>(kLeakySlope)) <= 1e-6;
}

static bool check_film_inactive(const JsonSpan &sp)
{
    if (!sp.valid() || is_null_span(sp)) {
        return true;
    }
    bool b = false;
    if (parse_bool_span(sp, &b)) {
        return !b;
    }
    bool active = false;
    const bool ok = for_each_object_member(sp, [&](const std::string &k, const JsonSpan &v) {
        if (k == "active") {
            return parse_bool_span(v, &active);
        }
        return true;
    });
    return ok && !active;
}

struct MetadataFields {
    bool has_loudness = false;
    double loudness = 0.0;
    bool has_input_level = false;
    double input_level = 0.0;
    bool has_output_level = false;
    double output_level = 0.0;
};

static void parse_metadata_span(const JsonSpan &meta_sp, MetadataFields *out)
{
    if (!meta_sp.valid() || is_null_span(meta_sp)) {
        return;
    }
    (void)for_each_object_member(meta_sp, [&](const std::string &k, const JsonSpan &v) {
        if (is_null_span(v)) {
            return true;
        }
        double d = 0.0;
        if (k == "loudness" && parse_double_span(v, &d)) {
            out->has_loudness = true;
            out->loudness = d;
        } else if (k == "input_level_dbu" && parse_double_span(v, &d)) {
            out->has_input_level = true;
            out->input_level = d;
        } else if (k == "output_level_dbu" && parse_double_span(v, &d)) {
            out->has_output_level = true;
            out->output_level = d;
        }
        return true;
    });
}

static bool validate_a2_wavenet_config(const JsonSpan &cfg_sp, int *out_channels, char *err_buf, size_t err_len)
{
    JsonSpan layers_sp, head_sp, cond_sp, hs_sp;
    int in_channels = 1;

    const bool cfg_ok = for_each_object_member(cfg_sp, [&](const std::string &k, const JsonSpan &v) {
        if (k == "layers") {
            layers_sp = v;
        } else if (k == "head") {
            head_sp = v;
        } else if (k == "condition_dsp") {
            cond_sp = v;
        } else if (k == "head_scale") {
            hs_sp = v;
        } else if (k == "in_channels") {
            if (!parse_int_span(v, &in_channels)) {
                return false;
            }
        }
        return true;
    });
    if (!cfg_ok || !layers_sp.valid()) {
        write_err(err_buf, err_len, "Invalid WaveNet config JSON");
        return false;
    }
    if (!is_null_span(head_sp)) {
        write_err(err_buf, err_len, "Unsupported WaveNet post-stack head (non-A2)");
        return false;
    }
    if (!is_null_span(cond_sp)) {
        write_err(err_buf, err_len, "Unsupported WaveNet condition_dsp");
        return false;
    }
    double hs_dummy = 0.0;
    if (!hs_sp.valid() || !parse_double_span(hs_sp, &hs_dummy) || in_channels != 1) {
        write_err(err_buf, err_len, "Unsupported WaveNet input/head_scale config");
        return false;
    }

    JsonSpan la_sp;
    size_t la_count = 0;
    if (!for_each_array_element(layers_sp, [&](size_t, const JsonSpan &elem) {
            la_sp = elem;
            ++la_count;
            return true;
        }) ||
        la_count != 1) {
        write_err(err_buf, err_len, "Unsupported %u-array WaveNet (A2 has 1 layer array)",
                  static_cast<unsigned>(la_count));
        return false;
    }

    int input_size = 0, condition_size = 0, ch = 0, bn = 0;
    int groups_input = 1, groups_mixin = 1;
    bool gated_flag = false;
    JsonSpan ks_sp, dl_sp, act_sp, gm_sp, sa_sp, h1x1_sp, l1x1_sp, lah_sp, slim_sp;
    bool films_ok = true;

    const bool la_ok = for_each_object_member(la_sp, [&](const std::string &k, const JsonSpan &v) {
        if (k == "input_size") {
            return parse_int_span(v, &input_size);
        }
        if (k == "condition_size") {
            return parse_int_span(v, &condition_size);
        }
        if (k == "channels") {
            return parse_int_span(v, &ch);
        }
        if (k == "bottleneck") {
            bn = ch;
            return parse_int_span(v, &bn);
        }
        if (k == "kernel_sizes") {
            ks_sp = v;
        } else if (k == "dilations") {
            dl_sp = v;
        } else if (k == "activation") {
            act_sp = v;
        } else if (k == "gating_mode") {
            gm_sp = v;
        } else if (k == "gated") {
            (void)parse_bool_span(v, &gated_flag);
        } else if (k == "secondary_activation") {
            sa_sp = v;
        } else if (k == "head1x1") {
            h1x1_sp = v;
        } else if (k == "layer1x1") {
            l1x1_sp = v;
        } else if (k == "head") {
            lah_sp = v;
        } else if (k == "groups_input") {
            return parse_int_span(v, &groups_input);
        } else if (k == "groups_input_mixin") {
            return parse_int_span(v, &groups_mixin);
        } else if (k == "slimmable") {
            slim_sp = v;
        } else if (k == "conv_pre_film" || k == "conv_post_film" || k == "input_mixin_pre_film" ||
                   k == "input_mixin_post_film" || k == "activation_pre_film" || k == "activation_post_film" ||
                   k == "layer1x1_post_film" || k == "head1x1_post_film") {
            if (!check_film_inactive(v)) {
                films_ok = false;
            }
        }
        return true;
    });

    if (!la_ok || !films_ok || gated_flag || !is_null_span(slim_sp) || input_size != 1 || condition_size != 1 ||
        groups_input != 1 || groups_mixin != 1) {
        write_err(err_buf, err_len, "Unsupported non-A2 WaveNet layer parameters");
        return false;
    }
    if (bn == 0) {
        bn = ch;
    }
    if (ch != bn || (ch != NAM_RISCV_CHANNELS_LITE && ch != NAM_RISCV_CHANNELS_FULL)) {
        write_err(err_buf, err_len, "Unsupported WaveNet channels=%d bottleneck=%d (A2 requires 3 or 8)", ch, bn);
        return false;
    }

    size_t ks_n = 0;
    bool ks_match = ks_sp.valid() && for_each_array_element(ks_sp, [&](size_t i, const JsonSpan &el) {
                        int kv = 0;
                        if (i >= static_cast<size_t>(kNumLayers) || !parse_int_span(el, &kv) || kv != kKernelSizes[i]) {
                            return false;
                        }
                        ++ks_n;
                        return true;
                    });
    if (!ks_match || ks_n != static_cast<size_t>(kNumLayers)) {
        write_err(err_buf, err_len, "WaveNet kernel_sizes do not match 23-layer A2 topology");
        return false;
    }

    size_t dl_n = 0;
    bool dl_match = dl_sp.valid() && for_each_array_element(dl_sp, [&](size_t i, const JsonSpan &el) {
                        int dv = 0;
                        if (i >= static_cast<size_t>(kNumLayers) || !parse_int_span(el, &dv) || dv != kDilations[i]) {
                            return false;
                        }
                        ++dl_n;
                        return true;
                    });
    if (!dl_match || dl_n != static_cast<size_t>(kNumLayers)) {
        write_err(err_buf, err_len, "WaveNet dilations do not match 23-layer A2 topology");
        return false;
    }

    if (!act_sp.valid()) {
        write_err(err_buf, err_len, "Missing WaveNet activation config");
        return false;
    }
    const char *ap = act_sp.p;
    skip_ws(ap, act_sp.end);
    if (ap < act_sp.end && *ap == '[') {
        size_t act_n = 0;
        const bool act_ok = for_each_array_element(act_sp, [&](size_t i, const JsonSpan &el) {
            if (i >= static_cast<size_t>(kNumLayers) || !check_leaky_relu_001(el)) {
                return false;
            }
            ++act_n;
            return true;
        });
        if (!act_ok || act_n != static_cast<size_t>(kNumLayers)) {
            write_err(err_buf, err_len, "WaveNet activations must be 23x LeakyReLU(0.01)");
            return false;
        }
    } else if (!check_leaky_relu_001(act_sp)) {
        write_err(err_buf, err_len, "WaveNet activation must be LeakyReLU(0.01)");
        return false;
    }

    if (gm_sp.valid() && !is_null_span(gm_sp)) {
        std::string gms;
        if (parse_string_span(gm_sp, &gms)) {
            if (gms != "none") {
                write_err(err_buf, err_len, "Gated WaveNet is not A2");
                return false;
            }
        } else {
            size_t gm_n = 0;
            const bool gm_ok = for_each_array_element(gm_sp, [&](size_t, const JsonSpan &el) {
                std::string s;
                if (!parse_string_span(el, &s) || s != "none") {
                    return false;
                }
                ++gm_n;
                return true;
            });
            if (!gm_ok || gm_n != static_cast<size_t>(kNumLayers)) {
                write_err(err_buf, err_len, "Gated WaveNet is not A2");
                return false;
            }
        }
    }

    if (sa_sp.valid() && !is_null_span(sa_sp)) {
        size_t sa_n = 0;
        const bool sa_ok = for_each_array_element(sa_sp, [&](size_t, const JsonSpan &el) {
            if (!is_null_span(el)) {
                return false;
            }
            ++sa_n;
            return true;
        });
        if (!sa_ok || sa_n != static_cast<size_t>(kNumLayers)) {
            write_err(err_buf, err_len, "Secondary activations not supported on A2");
            return false;
        }
    }

    if (h1x1_sp.valid() && !is_null_span(h1x1_sp)) {
        bool h1_act = false;
        (void)for_each_object_member(h1x1_sp, [&](const std::string &k, const JsonSpan &v) {
            if (k == "active") {
                (void)parse_bool_span(v, &h1_act);
            }
            return true;
        });
        if (h1_act) {
            write_err(err_buf, err_len, "WaveNet head1x1 active (non-A2)");
            return false;
        }
    }

    bool l1_act = false;
    int l1_groups = 1;
    if (!l1x1_sp.valid() ||
        !for_each_object_member(l1x1_sp, [&](const std::string &k, const JsonSpan &v) {
            if (k == "active") {
                return parse_bool_span(v, &l1_act);
            }
            if (k == "groups") {
                return parse_int_span(v, &l1_groups);
            }
            return true;
        }) ||
        !l1_act || l1_groups != 1) {
        write_err(err_buf, err_len, "WaveNet layer1x1 mismatch (non-A2)");
        return false;
    }

    int head_out_ch = 0, head_k = 0, head_dil = 1;
    bool head_bias = false;
    if (!lah_sp.valid() ||
        !for_each_object_member(lah_sp, [&](const std::string &k, const JsonSpan &v) {
            if (k == "out_channels") {
                return parse_int_span(v, &head_out_ch);
            }
            if (k == "kernel_size") {
                return parse_int_span(v, &head_k);
            }
            if (k == "head_dilation") {
                return parse_int_span(v, &head_dil);
            }
            if (k == "bias") {
                return parse_bool_span(v, &head_bias);
            }
            return true;
        }) ||
        head_out_ch != 1 || head_k != kHeadKernelSize || head_dil != 1 || !head_bias) {
        write_err(err_buf, err_len, "WaveNet head rechannel mismatch (A2 requires k=16 bias=true)");
        return false;
    }

    *out_channels = ch;
    return true;
}

struct ModelObjectFields {
    std::string version;
    std::string arch;
    bool has_version = false;
    bool has_arch = false;
    bool has_sr = false;
    double sample_rate = -1.0;
    JsonSpan config_sp;
    JsonSpan weights_sp;
    JsonSpan metadata_sp;
};

static bool extract_model_object_fields(const JsonSpan &obj_sp, bool require_version, ModelObjectFields *out)
{
    const bool ok = for_each_object_member(obj_sp, [&](const std::string &k, const JsonSpan &v) {
        if (k == "version") {
            if (!parse_string_span(v, &out->version)) {
                return false;
            }
            out->has_version = true;
        } else if (k == "architecture") {
            if (!parse_string_span(v, &out->arch)) {
                return false;
            }
            out->has_arch = true;
        } else if (k == "sample_rate") {
            if (!is_null_span(v)) {
                if (!parse_double_span(v, &out->sample_rate)) {
                    return false;
                }
                out->has_sr = true;
            }
        } else if (k == "config") {
            out->config_sp = v;
        } else if (k == "weights") {
            out->weights_sp = v;
        } else if (k == "metadata") {
            out->metadata_sp = v;
        }
        return true;
    });
    if (!ok || !out->has_arch || !out->config_sp.valid() || !out->weights_sp.valid()) {
        return false;
    }
    if (require_version && !out->has_version) {
        return false;
    }
    return true;
}

} // namespace

esp_err_t parse_nam_json_buffer(const char *buf, size_t len, float slim_value, bool load_weights,
                                std::vector<float> *out_weights, nam_riscv_meta_t *out_meta, char *err_buf,
                                size_t err_len)
{
    if (buf == nullptr || len == 0 || out_meta == nullptr) {
        write_err(err_buf, err_len, "Empty .nam buffer");
        return ESP_ERR_INVALID_ARG;
    }
    std::memset(out_meta, 0, sizeof(*out_meta));

    const char *p = buf;
    const char *end = buf + len;
    if (end - p >= 3 && static_cast<uint8_t>(p[0]) == 0xEFu && static_cast<uint8_t>(p[1]) == 0xBBu &&
        static_cast<uint8_t>(p[2]) == 0xBFu) {
        p += 3;
    }

    JsonSpan root_sp;
    if (!skip_value(p, end, &root_sp)) {
        write_err(err_buf, err_len, "Invalid JSON syntax in .nam file");
        return ESP_FAIL;
    }

    ModelObjectFields root;
    if (!extract_model_object_fields(root_sp, true, &root)) {
        write_err(err_buf, err_len, "Missing required .nam keys (version/architecture/config/weights)");
        return ESP_FAIL;
    }
    if (!verify_semver_supported(root.version)) {
        write_err(err_buf, err_len, "Unsupported .nam version '%s'", root.version.c_str());
        return ESP_ERR_NOT_SUPPORTED;
    }

    MetadataFields top_md;
    parse_metadata_span(root.metadata_sp, &top_md);
    double resolved_sr = (root.has_sr && root.sample_rate > 0.0) ? root.sample_rate : 48000.0;

    if (root.arch == "SlimmableContainer") {
        JsonSpan submodels_sp;
        (void)for_each_object_member(root.config_sp, [&](const std::string &k, const JsonSpan &v) {
            if (k == "submodels") {
                submodels_sp = v;
            }
            return true;
        });
        if (!submodels_sp.valid()) {
            write_err(err_buf, err_len, "SlimmableContainer missing 'submodels'");
            return ESP_FAIL;
        }

        struct SubEntry {
            double max_value = 1.0;
            JsonSpan model_sp;
        };
        std::vector<SubEntry> subs;
        const bool subs_ok = for_each_array_element(submodels_sp, [&](size_t, const JsonSpan &el) {
            SubEntry se;
            bool has_mv = false;
            const bool m_ok = for_each_object_member(el, [&](const std::string &k, const JsonSpan &v) {
                if (k == "max_value") {
                    has_mv = parse_double_span(v, &se.max_value);
                    return has_mv;
                }
                if (k == "model") {
                    se.model_sp = v;
                }
                return true;
            });
            if (!m_ok || !has_mv || !se.model_sp.valid()) {
                return false;
            }
            subs.push_back(se);
            return true;
        });
        if (!subs_ok || subs.empty()) {
            write_err(err_buf, err_len, "Invalid SlimmableContainer submodels");
            return ESP_FAIL;
        }

        size_t sel = subs.size() - 1u;
        for (size_t i = 0; i < subs.size(); ++i) {
            if (static_cast<double>(slim_value) < subs[i].max_value) {
                sel = i;
                break;
            }
        }

        uint32_t total_file_w = 0;
        MetadataFields last_sub_md;
        for (size_t i = 0; i < subs.size(); ++i) {
            ModelObjectFields smf;
            if (!extract_model_object_fields(subs[i].model_sp, false, &smf)) {
                write_err(err_buf, err_len, "Invalid submodel[%u] in SlimmableContainer", static_cast<unsigned>(i));
                return ESP_FAIL;
            }
            uint32_t sub_wc = 0;
            if (!stream_float_array(smf.weights_sp, false, nullptr, &sub_wc)) {
                write_err(err_buf, err_len, "Invalid weights in submodel[%u]", static_cast<unsigned>(i));
                return ESP_FAIL;
            }
            total_file_w += sub_wc;
            if (i + 1u == subs.size()) {
                parse_metadata_span(smf.metadata_sp, &last_sub_md);
            }
        }

        ModelObjectFields active_sm;
        if (!extract_model_object_fields(subs[sel].model_sp, false, &active_sm)) {
            write_err(err_buf, err_len, "Invalid active submodel");
            return ESP_FAIL;
        }
        if (active_sm.arch != "WaveNet") {
            write_err(err_buf, err_len, "Unsupported submodel architecture '%s' (WaveNet A2 required)",
                      active_sm.arch.c_str());
            return ESP_ERR_NOT_SUPPORTED;
        }

        int a2_ch = 0;
        if (!validate_a2_wavenet_config(active_sm.config_sp, &a2_ch, err_buf, err_len)) {
            return ESP_ERR_NOT_SUPPORTED;
        }

        const uint32_t expected_w = expected_a2_weight_count(a2_ch);
        if (load_weights && out_weights != nullptr) {
            out_weights->clear();
            out_weights->reserve(expected_w);
        }
        uint32_t active_wc = 0;
        if (!stream_float_array(active_sm.weights_sp, load_weights, out_weights, &active_wc) ||
            active_wc != expected_w) {
            write_err(err_buf, err_len, "Submodel weight count %u != expected %u", static_cast<unsigned>(active_wc),
                      static_cast<unsigned>(expected_w));
            return ESP_FAIL;
        }

        MetadataFields active_md;
        parse_metadata_span(active_sm.metadata_sp, &active_md);
        if (active_sm.has_sr && active_sm.sample_rate > 0.0) {
            resolved_sr = active_sm.sample_rate;
        }

        std::snprintf(out_meta->architecture, sizeof(out_meta->architecture), "Slimmable(WaveNet)");
        out_meta->channels = a2_ch;
        out_meta->submodel_count = static_cast<int>(subs.size());
        out_meta->weight_count = active_wc;
        out_meta->total_file_weights = total_file_w;
        out_meta->sample_rate_hz = resolved_sr;
        out_meta->is_slimmable = true;

        if (active_md.has_loudness) {
            out_meta->has_loudness = true;
            out_meta->loudness_db = active_md.loudness;
        } else if (top_md.has_loudness) {
            out_meta->has_loudness = true;
            out_meta->loudness_db = top_md.loudness;
        } else if (last_sub_md.has_loudness) {
            out_meta->has_loudness = true;
            out_meta->loudness_db = last_sub_md.loudness;
        }
        out_meta->has_input_level = active_md.has_input_level ? true : top_md.has_input_level;
        out_meta->input_level_dbu = active_md.has_input_level ? active_md.input_level : top_md.input_level;
        out_meta->has_output_level = active_md.has_output_level ? true : top_md.has_output_level;
        out_meta->output_level_dbu = active_md.has_output_level ? active_md.output_level : top_md.output_level;
        return ESP_OK;
    }

    if (root.arch != "WaveNet") {
        write_err(err_buf, err_len, "Unsupported architecture '%s' (WaveNet A2 3ch/8ch only)", root.arch.c_str());
        return ESP_ERR_NOT_SUPPORTED;
    }

    int a2_ch = 0;
    if (!validate_a2_wavenet_config(root.config_sp, &a2_ch, err_buf, err_len)) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    const uint32_t expected_w = expected_a2_weight_count(a2_ch);
    if (load_weights && out_weights != nullptr) {
        out_weights->clear();
        out_weights->reserve(expected_w);
    }
    uint32_t wc = 0;
    if (!stream_float_array(root.weights_sp, load_weights, out_weights, &wc) || wc != expected_w) {
        write_err(err_buf, err_len, "Weight count %u != expected %u for %dch A2", static_cast<unsigned>(wc),
                  static_cast<unsigned>(expected_w), a2_ch);
        return ESP_FAIL;
    }

    std::snprintf(out_meta->architecture, sizeof(out_meta->architecture), "WaveNet");
    out_meta->channels = a2_ch;
    out_meta->submodel_count = 1;
    out_meta->weight_count = wc;
    out_meta->total_file_weights = wc;
    out_meta->sample_rate_hz = resolved_sr;
    out_meta->is_slimmable = false;
    out_meta->has_loudness = top_md.has_loudness;
    out_meta->loudness_db = top_md.loudness;
    out_meta->has_input_level = top_md.has_input_level;
    out_meta->input_level_dbu = top_md.input_level;
    out_meta->has_output_level = top_md.has_output_level;
    out_meta->output_level_dbu = top_md.output_level;
    return ESP_OK;
}

} // namespace nam_riscv_detail
