#include "console.h"

#include "audio_task.h"
#include "board_audio.h"
#include "dsp_settings.h"
#include "ir_store.h"
#include "model_store.h"
#include "remote_load.h"
#include "sdcard.h"
#include "sdkconfig.h"
#include "usb_audio.h"

#ifdef CONFIG_ESP_NAM_TONE_EQ
#include "tone_eq.h"
#endif

#include "esp_console.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_private/esp_clk.h"

#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>

static const char *TAG = "console";

static int cmd_gain(int argc, char **argv)
{
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    if (argc == 1) {
        printf("gain %.1f dB\n", stats.input_gain_db);
        return 0;
    }
    if (argc != 2) {
        printf("gain <dB>\n");
        return 1;
    }
    char *end = nullptr;
    const float db = strtof(argv[1], &end);
    if (end == argv[1] || db < -20.0f || db > 20.0f) {
        printf("gain is -20 to 20 dB\n");
        return 1;
    }
    audio_task_set_input_gain_db(db);
    dsp_settings_UpdateInputGain(db);
    printf("gain %.1f dB\n", db);
    return 0;
}

static int cmd_outgain(int argc, char **argv)
{
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    if (argc == 1) {
        printf("outgain %.1f dB (norm %.2f dB, total %.2f dB)\n", stats.output_trim_db, stats.model_norm_db,
               stats.output_gain_db);
        return 0;
    }
    if (argc != 2) {
        printf("outgain <dB>\n");
        return 1;
    }
    char *end = nullptr;
    const float db = strtof(argv[1], &end);
    if (end == argv[1] || db < -20.0f || db > 20.0f) {
        printf("outgain is -20 to 20 dB\n");
        return 1;
    }
    audio_task_set_output_trim_db(db);
    dsp_settings_UpdateOutputTrim(db);
    audio_task_copy_stats(&stats);
    printf("outgain %.1f dB (norm %.2f dB, total %.2f dB)\n", stats.output_trim_db, stats.model_norm_db,
           stats.output_gain_db);
    return 0;
}

static int cmd_bypass(int argc, char **argv)
{
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    if (argc == 1) {
        printf("bypass %d\n", stats.bypass);
        return 0;
    }
    if (argc != 2 || (argv[1][0] != '0' && argv[1][0] != '1') || argv[1][1] != '\0') {
        printf("bypass <0|1>\n");
        return 1;
    }
    const int bypass = argv[1][0] == '1';
    audio_task_set_bypass(bypass);
    printf("bypass %d\n", bypass);
    return 0;
}

#ifdef CONFIG_ESP_NAM_CODEC
static int cmd_hw_bypass(int argc, char **argv)
{
    if (argc == 1) {
        printf("hw_bypass %d\n", board_audio_get_hw_bypass() ? 1 : 0);
        return 0;
    }
    if (argc != 2 || (argv[1][0] != '0' && argv[1][0] != '1') || argv[1][1] != '\0') {
        printf("hw_bypass <0|1>\n");
        return 1;
    }
    const bool enable = argv[1][0] == '1';
    const esp_err_t err = board_audio_set_hw_bypass(enable);
    if (err != ESP_OK) {
        printf("hw_bypass failed: %s\n", esp_err_to_name(err));
        return 1;
    }
    printf("hw_bypass %d\n", enable ? 1 : 0);
    return 0;
}
#endif /* CONFIG_ESP_NAM_CODEC */

#ifdef CONFIG_ESP_NAM_NOISE_GATE
static int cmd_gate(int argc, char **argv)
{
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    if (argc == 1) {
        if (stats.gate_enabled == 0) {
            printf("gate off (threshold %.1f dB release %.0f ms)\n", stats.gate_threshold_db, stats.gate_release_ms);
        } else {
            printf("gate %.1f dB release %.0f ms open %d\n", stats.gate_threshold_db, stats.gate_release_ms,
                   stats.gate_open);
        }
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "off") == 0) {
        audio_task_set_gate(0, stats.gate_threshold_db, stats.gate_release_ms);
        dsp_settings_UpdateGate(0, stats.gate_threshold_db, stats.gate_release_ms);
        printf("gate off\n");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "on") == 0) {
        audio_task_set_gate(1, stats.gate_threshold_db, stats.gate_release_ms);
        dsp_settings_UpdateGate(1, stats.gate_threshold_db, stats.gate_release_ms);
        printf("gate %.1f dB release %.0f ms\n", stats.gate_threshold_db, stats.gate_release_ms);
        return 0;
    }
    if (argc != 2 && argc != 3) {
        printf("gate <dB> [release_ms] | on | off\n");
        return 1;
    }
    char *end = nullptr;
    const float db = strtof(argv[1], &end);
    if (end == argv[1] || db < -80.0f || db > -20.0f) {
        printf("gate threshold is -80 to -20 dB\n");
        return 1;
    }
    float release = stats.gate_release_ms;
    if (argc == 3) {
        end = nullptr;
        release = strtof(argv[2], &end);
        if (end == argv[2] || release < 20.0f || release > 500.0f) {
            printf("gate release is 20 to 500 ms\n");
            return 1;
        }
    }
    audio_task_set_gate(1, db, release);
    dsp_settings_UpdateGate(1, db, release);
    printf("gate %.1f dB release %.0f ms\n", db, release);
    return 0;
}
#endif /* CONFIG_ESP_NAM_NOISE_GATE */

static int cmd_slim(int argc, char **argv)
{
    model_store_info_t info = {};
    model_store_get_info(&info);
    if (argc == 1) {
        printf("slim %.2f (%s, active channels %d)\n", info.slim_value, info.slim_value < 0.5f ? "lite" : "full",
               info.channels);
        return 0;
    }
    if (argc != 2) {
        printf("slim <lite|full|0.0..1.0>\n");
        return 1;
    }
    float val = 0.0f;
    if (strcasecmp(argv[1], "lite") == 0 || strcasecmp(argv[1], "nano") == 0) {
        val = 0.0f;
    } else if (strcasecmp(argv[1], "full") == 0 || strcasecmp(argv[1], "std") == 0 ||
               strcasecmp(argv[1], "standard") == 0) {
        val = 1.0f;
    } else {
        char *end = nullptr;
        val = strtof(argv[1], &end);
        if (end == argv[1] || val < 0.0f || val > 1.0f) {
            printf("slim <lite|full|0.0..1.0>\n");
            return 1;
        }
    }
    dsp_settings_UpdateSlim(val);
    return model_store_set_slim_sync(val);
}

#ifdef CONFIG_ESP_NAM_TONE_EQ
static void print_eq_status(int enabled, float bass, float mid, float treble)
{
    printf("eq %s  bass %.1f (%+.1f dB @ %d Hz)  mid %.1f (%+.1f dB @ %d Hz)  treble %.1f (%+.1f dB @ %d Hz)\n",
           enabled ? "on" : "off", bass, tone_eq_dial_to_db(bass), TONE_EQ_BASS_FC_HZ, mid, tone_eq_dial_to_db(mid),
           TONE_EQ_MID_FC_HZ, treble, tone_eq_dial_to_db(treble), TONE_EQ_TREBLE_FC_HZ);
}

static int cmd_eq(int argc, char **argv)
{
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    if (argc == 1) {
        print_eq_status(stats.eq_enabled, stats.eq_bass, stats.eq_mid, stats.eq_treble);
        return 0;
    }
    if (argc == 2) {
        if (strcasecmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0) {
            audio_task_set_eq(1, stats.eq_bass, stats.eq_mid, stats.eq_treble);
            dsp_settings_UpdateEq(1, stats.eq_bass, stats.eq_mid, stats.eq_treble);
            print_eq_status(1, stats.eq_bass, stats.eq_mid, stats.eq_treble);
            return 0;
        }
        if (strcasecmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0) {
            audio_task_set_eq(0, stats.eq_bass, stats.eq_mid, stats.eq_treble);
            dsp_settings_UpdateEq(0, stats.eq_bass, stats.eq_mid, stats.eq_treble);
            print_eq_status(0, stats.eq_bass, stats.eq_mid, stats.eq_treble);
            return 0;
        }
        if (strcasecmp(argv[1], "flat") == 0 || strcasecmp(argv[1], "reset") == 0) {
            audio_task_set_eq(stats.eq_enabled, 5.0f, 5.0f, 5.0f);
            dsp_settings_UpdateEq(stats.eq_enabled, 5.0f, 5.0f, 5.0f);
            print_eq_status(stats.eq_enabled, 5.0f, 5.0f, 5.0f);
            return 0;
        }
        printf("eq [<bass 0..10> <mid 0..10> <treble 0..10> | flat | on | off]\n");
        return 1;
    }
    if (argc == 4) {
        char *eb = nullptr;
        char *em = nullptr;
        char *et = nullptr;
        const float bass = strtof(argv[1], &eb);
        const float mid = strtof(argv[2], &em);
        const float treble = strtof(argv[3], &et);
        if (eb == argv[1] || em == argv[2] || et == argv[3] || bass < 0.0f || bass > 10.0f || mid < 0.0f ||
            mid > 10.0f || treble < 0.0f || treble > 10.0f) {
            printf("eq dials must be in 0.0 to 10.0 (5.0 = 0.0 dB flat)\n");
            return 1;
        }
        audio_task_set_eq(1, bass, mid, treble);
        dsp_settings_UpdateEq(1, bass, mid, treble);
        print_eq_status(1, bass, mid, treble);
        return 0;
    }
    printf("eq [<bass 0..10> <mid 0..10> <treble 0..10> | flat | on | off]\n");
    return 1;
}
#endif /* CONFIG_ESP_NAM_TONE_EQ */

static const char *route_name(int route)
{
    return route == AUDIO_ROUTE_USB ? "usb" : "i2s";
}

static void print_audio_status(void)
{
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    uac_audio_status_t uac = {};
    usb_audio_get_status(&uac);

#ifdef CONFIG_ESP_NAM_CODEC
    printf("i2s_codec %s\n", stats.i2s_available ? "online (ES8388 @ 0x10)"
#ifdef CONFIG_ESP_NAM_USB_AUDIO
                                                 : "offline (fallback to usb)");
#else
                                                 : "offline (timer pacer)");
#endif
#else
    printf("i2s_codec disabled (CONFIG_ESP_NAM_CODEC=n)\n");
#endif

    printf("in_route  pref=%s active=%s%s\n", route_name(stats.in_route_pref), route_name(stats.in_route_active),
           (!stats.i2s_available && stats.in_route_pref == AUDIO_ROUTE_I2S &&
            stats.in_route_active == AUDIO_ROUTE_USB)
               ? " (fallback)"
               : "");
    printf("out_route pref=%s active=%s%s\n", route_name(stats.out_route_pref), route_name(stats.out_route_active),
           (!stats.i2s_available && stats.out_route_pref == AUDIO_ROUTE_I2S &&
            stats.out_route_active == AUDIO_ROUTE_USB)
               ? " (fallback)"
               : "");

#ifdef CONFIG_ESP_NAM_USB_AUDIO
    printf("usb_host  %s\n", uac.initialized ? "ready (OTG_HS Type-C/A, UAC 1.0 / 2.0 FS+HS)" : "offline");

    if (uac.rx.connected && uac.rx.format_supported) {
        printf("usb_rx    connected (UAC %u.0 %s \"%s\" %04x:%04x, addr=%u iface=%u alt=%u, %" PRIu32
               " Hz, %u-bit/%uB, %uch, sel_ch=%d, streaming=%d, fill=%" PRIu32 "f, underruns=%" PRIu32
               ", overruns=%" PRIu32 ")\n",
               uac.rx.uac_version ? uac.rx.uac_version : 1U, uac.rx.high_speed ? "HS" : "FS",
               uac.rx.product, uac.rx.vid, uac.rx.pid, uac.rx.addr, uac.rx.iface_num, uac.rx.alt_setting,
               uac.rx.sample_rate_hz, uac.rx.bit_resolution, uac.rx.subframe_size, uac.rx.channels, stats.usb_in_ch,
               uac.rx.streaming ? 1 : 0, uac.rx.ring_fill_frames, uac.rx.underruns, uac.rx.overruns);
    } else if (uac.rx.connected) {
        printf("usb_rx    unsupported (UAC %u.0 %s \"%s\" %04x:%04x, addr=%u iface=%u, no 48000 Hz 16/24/32-bit PCM alt)\n",
               uac.rx.uac_version ? uac.rx.uac_version : 1U, uac.rx.high_speed ? "HS" : "FS",
               uac.rx.product, uac.rx.vid, uac.rx.pid, uac.rx.addr, uac.rx.iface_num);
    } else {
        printf("usb_rx    disconnected (sel_ch=%d)\n", stats.usb_in_ch);
    }

    if (uac.tx.connected && uac.tx.format_supported) {
        printf("usb_tx    connected (UAC %u.0 %s \"%s\" %04x:%04x, addr=%u iface=%u alt=%u, %" PRIu32
               " Hz, %u-bit/%uB, %uch, vol=%d%%, streaming=%d, fill=%" PRIu32 "f, underruns=%" PRIu32
               ", overruns=%" PRIu32 ")\n",
               uac.tx.uac_version ? uac.tx.uac_version : 1U, uac.tx.high_speed ? "HS" : "FS",
               uac.tx.product, uac.tx.vid, uac.tx.pid, uac.tx.addr, uac.tx.iface_num, uac.tx.alt_setting,
               uac.tx.sample_rate_hz, uac.tx.bit_resolution, uac.tx.subframe_size, uac.tx.channels, stats.usb_out_vol,
               uac.tx.streaming ? 1 : 0, uac.tx.ring_fill_frames, uac.tx.underruns, uac.tx.overruns);
    } else if (uac.tx.connected) {
        printf("usb_tx    unsupported (UAC %u.0 %s \"%s\" %04x:%04x, addr=%u iface=%u, no 48000 Hz 16/24/32-bit PCM alt)\n",
               uac.tx.uac_version ? uac.tx.uac_version : 1U, uac.tx.high_speed ? "HS" : "FS",
               uac.tx.product, uac.tx.vid, uac.tx.pid, uac.tx.addr, uac.tx.iface_num);
    } else {
        printf("usb_tx    disconnected (vol=%d%%)\n", stats.usb_out_vol);
    }
#else
    printf("usb_host  disabled (CONFIG_ESP_NAM_USB_AUDIO=n)\n");
#endif

    const size_t dma_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    printf("l2mem_dma_free %lu\n", static_cast<unsigned long>(dma_free));
}

static int parse_route_arg(const char *arg, int *out_route)
{
    if (strcasecmp(arg, "i2s") == 0) {
#ifdef CONFIG_ESP_NAM_CODEC
        *out_route = AUDIO_ROUTE_I2S;
        return 0;
#else
        printf("i2s codec is disabled (CONFIG_ESP_NAM_CODEC=n)\n");
        return -2;
#endif
    }
    if (strcasecmp(arg, "usb") == 0) {
#ifdef CONFIG_ESP_NAM_USB_AUDIO
        *out_route = AUDIO_ROUTE_USB;
        return 0;
#else
        printf("usb audio is disabled (CONFIG_ESP_NAM_USB_AUDIO=n)\n");
        return -2;
#endif
    }
    return -1;
}

static int cmd_audio(int argc, char **argv)
{
    if (argc == 1) {
        print_audio_status();
        return 0;
    }
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);

    if (argc == 3 && strcasecmp(argv[1], "in") == 0) {
        int r = 0;
        const int rc = parse_route_arg(argv[2], &r);
        if (rc != 0) {
            if (rc == -1) {
                printf("audio in <i2s|usb>\n");
            }
            return 1;
        }
        audio_task_set_input_route(r);
        dsp_settings_UpdateRoutes(r, stats.out_route_pref);
        audio_task_copy_stats(&stats);
        printf("in_route pref=%s active=%s%s\n", route_name(stats.in_route_pref), route_name(stats.in_route_active),
               (!stats.i2s_available && stats.in_route_pref == AUDIO_ROUTE_I2S &&
                stats.in_route_active == AUDIO_ROUTE_USB)
                   ? " (ES8388 offline, fallback to usb)"
                   : "");
        return 0;
    }
    if (argc == 3 && strcasecmp(argv[1], "out") == 0) {
        int r = 0;
        const int rc = parse_route_arg(argv[2], &r);
        if (rc != 0) {
            if (rc == -1) {
                printf("audio out <i2s|usb>\n");
            }
            return 1;
        }
        audio_task_set_output_route(r);
        dsp_settings_UpdateRoutes(stats.in_route_pref, r);
        audio_task_copy_stats(&stats);
        printf("out_route pref=%s active=%s%s\n", route_name(stats.out_route_pref), route_name(stats.out_route_active),
               (!stats.i2s_available && stats.out_route_pref == AUDIO_ROUTE_I2S &&
                stats.out_route_active == AUDIO_ROUTE_USB)
                   ? " (ES8388 offline, fallback to usb)"
                   : "");
        return 0;
    }
#ifdef CONFIG_ESP_NAM_USB_AUDIO
    if (argc == 3 && strcasecmp(argv[1], "ch") == 0) {
        char *end = nullptr;
        const long ch = strtol(argv[2], &end, 10);
        if (end == argv[2] || *end != '\0' || (ch != 1 && ch != 2)) {
            printf("audio ch <1|2>\n");
            return 1;
        }
        audio_task_set_usb_input_channel(static_cast<int>(ch));
        dsp_settings_UpdateUsbChannel(static_cast<int>(ch));
        printf("usb_in_ch %ld\n", ch);
        return 0;
    }
    if (argc == 3 && strcasecmp(argv[1], "vol") == 0) {
        char *end = nullptr;
        const long vol = strtol(argv[2], &end, 10);
        if (end == argv[2] || *end != '\0' || vol < 0 || vol > 100) {
            printf("audio vol <0..100>\n");
            return 1;
        }
        audio_task_set_usb_output_volume(static_cast<int>(vol));
        dsp_settings_UpdateUsbVolume(static_cast<int>(vol));
        printf("usb_out_vol %ld%%\n", vol);
        return 0;
    }
#endif
    printf("audio [in <i2s|usb> | out <i2s|usb>"
#ifdef CONFIG_ESP_NAM_USB_AUDIO
           " | ch <1|2> | vol <0..100>"
#endif
           "]\n");
    return 1;
}

static int cmd_stats(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "reset") == 0) {
        audio_task_reset_perf_stats();
        printf("stats reset\n");
        return 0;
    }
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    uac_audio_status_t uac = {};
    usb_audio_get_status(&uac);
    const uint32_t cpu_hz = static_cast<uint32_t>(esp_clk_cpu_freq());
    const double process_ms =
        (stats.cycles_mean == 0 || cpu_hz == 0) ? 0.0 : (static_cast<double>(stats.cycles_mean) * 1000.0) / cpu_hz;
    const double block_ms = (1000.0 * BOARD_AUDIO_BLOCK_FRAMES) / BOARD_AUDIO_SAMPLE_RATE_HZ;
    const bool in_i2s = stats.i2s_available != 0 && stats.in_route_active == AUDIO_ROUTE_I2S;
    const bool out_i2s = stats.i2s_available != 0 && stats.out_route_active == AUDIO_ROUTE_I2S;
    const bool using_i2s = in_i2s || out_i2s;
    const double i2s_latency_ms = using_i2s ? (BOARD_AUDIO_DMA_DESC * block_ms) : 0.0;
    constexpr double kHalfCodecDelayMs = 0.30;
    constexpr double kUsbUrbMs = 2.00;
    const double in_lat_ms = in_i2s ? (block_ms + kHalfCodecDelayMs)
                                    : (stats.in_route_active == AUDIO_ROUTE_USB
                                           ? (kUsbUrbMs + (1000.0 * uac.rx.ring_fill_frames) / BOARD_AUDIO_SAMPLE_RATE_HZ)
                                           : 0.0);
    const double out_lat_ms = out_i2s ? (block_ms + kHalfCodecDelayMs)
                                      : (stats.out_route_active == AUDIO_ROUTE_USB
                                             ? ((1000.0 * uac.tx.ring_fill_frames) / BOARD_AUDIO_SAMPLE_RATE_HZ +
                                                3.0 * kUsbUrbMs)
                                             : 0.0);
    const double total_latency_ms = in_lat_ms + out_lat_ms + (using_i2s ? 0.0 : block_ms);
    const double stage_a_ms =
        (stats.stage_a_cycles == 0 || cpu_hz == 0) ? 0.0 : (static_cast<double>(stats.stage_a_cycles) * 1000.0) / cpu_hz;
    const double stage_b_ms =
        (stats.stage_b_cycles == 0 || cpu_hz == 0) ? 0.0 : (static_cast<double>(stats.stage_b_cycles) * 1000.0) / cpu_hz;
    const double ir_ms =
        (stats.ir_cycles == 0 || cpu_hz == 0) ? 0.0 : (static_cast<double>(stats.ir_cycles) * 1000.0) / cpu_hz;
    printf("cpu_hz %lu\n", static_cast<unsigned long>(cpu_hz));
    printf("blocks %lu\n", static_cast<unsigned long>(stats.blocks));
    printf("nam_blocks %lu\n", static_cast<unsigned long>(stats.nam_blocks));
    printf("nam_played %lu\n", static_cast<unsigned long>(stats.nam_played));
    printf("missed %lu\n", static_cast<unsigned long>(stats.missed));
    printf("io_errors %lu\n", static_cast<unsigned long>(stats.io_errors));
    printf("cycles_max %lu\n", static_cast<unsigned long>(stats.cycles_max));
    printf("cycles_mean %lu\n", static_cast<unsigned long>(stats.cycles_mean));
    printf("stage_a_cycles %lu\n", static_cast<unsigned long>(stats.stage_a_cycles));
    printf("stage_b_cycles %lu\n", static_cast<unsigned long>(stats.stage_b_cycles));
    printf("ir_cycles %lu\n", static_cast<unsigned long>(stats.ir_cycles));
    printf("stage_a_ms %.3f\n", stage_a_ms);
    printf("stage_b_ms %.3f\n", stage_b_ms);
    printf("ir_ms %.3f\n", ir_ms);
    printf("budget_cycles %lu\n", static_cast<unsigned long>(stats.budget_cycles));
    printf("process_ms %.2f\n", process_ms);
    printf("i2s_latency_ms %.2f\n", i2s_latency_ms);
    printf("total_latency_ms %.2f\n", total_latency_ms);
    printf("cpu0_busy_pct %d\n", stats.cpu0_busy_pct);
    printf("cpu1_busy_pct %d\n", stats.cpu1_busy_pct);
    printf("in_peak_db %.1f\n", stats.input_peak_db);
    printf("out_peak_db %.1f\n", stats.output_peak_db);
    printf("gain_db %.1f\n", stats.input_gain_db);
    printf("norm_db %.2f\n", stats.model_norm_db);
    printf("out_trim_db %.1f\n", stats.output_trim_db);
    printf("output_db %.2f\n", stats.output_gain_db);
    printf("gate_enabled %d\n", stats.gate_enabled);
    printf("gate_db %.1f\n", stats.gate_threshold_db);
    printf("gate_release_ms %.0f\n", stats.gate_release_ms);
    printf("gate_open %d\n", stats.gate_open);
    printf("eq_enabled %d\n", stats.eq_enabled);
    printf("eq_bass %.1f\n", stats.eq_bass);
    printf("eq_mid %.1f\n", stats.eq_mid);
    printf("eq_treble %.1f\n", stats.eq_treble);
    printf("ir_enabled %d\n", stats.ir_enabled);
    printf("bypass %d\n", stats.bypass);
    printf("hw_bypass %d\n", board_audio_get_hw_bypass() ? 1 : 0);
    printf("i2s_available %d\n", stats.i2s_available);
    printf("in_route %s (pref %s)\n", route_name(stats.in_route_active), route_name(stats.in_route_pref));
    printf("out_route %s (pref %s)\n", route_name(stats.out_route_active), route_name(stats.out_route_pref));
#ifdef CONFIG_ESP_NAM_USB_AUDIO
    printf("usb_in_ch %d\n", stats.usb_in_ch);
    printf("usb_out_vol %d\n", stats.usb_out_vol);
    printf("usb_rx_uac %u\n", uac.rx.connected ? uac.rx.uac_version : 0U);
    printf("usb_tx_uac %u\n", uac.tx.connected ? uac.tx.uac_version : 0U);
    printf("usb_rx_speed %s\n", uac.rx.connected ? (uac.rx.high_speed ? "hs" : "fs") : "none");
    printf("usb_tx_speed %s\n", uac.tx.connected ? (uac.tx.high_speed ? "hs" : "fs") : "none");
    printf("usb_rx_conn %d\n", (uac.rx.connected && uac.rx.format_supported) ? 1 : 0);
    printf("usb_tx_conn %d\n", (uac.tx.connected && uac.tx.format_supported) ? 1 : 0);
    printf("usb_rx_streaming %d\n", uac.rx.streaming ? 1 : 0);
    printf("usb_tx_streaming %d\n", uac.tx.streaming ? 1 : 0);
    printf("usb_underruns %lu\n", static_cast<unsigned long>(uac.rx.underruns + uac.tx.underruns));
    printf("usb_overruns %lu\n", static_cast<unsigned long>(uac.rx.overruns + uac.tx.overruns));
#endif
    printf("output_nam %d\n", stats.output_nam);
    printf("output_ir %d\n", stats.output_ir);

    model_store_info_t minfo = {};
    model_store_get_info(&minfo);
    printf("pie_self_test %s (max_lsb_diff %d)\n", minfo.pie_self_test_ok ? "pass" : "fail", minfo.pie_self_test_diff);
    printf("engine %s\n", minfo.engine);
    printf("model %s\n", minfo.name);
    printf("model_loading %d\n", minfo.loading ? 1 : 0);
    printf("model_arch %s\n", minfo.architecture);
    printf("model_channels %d\n", minfo.channels);
    printf("model_slim %.2f\n", minfo.slim_value);
    printf("model_p4cache %d\n", minfo.from_p4cache ? 1 : 0);
    printf("model_rms_error %.6f\n", minfo.rms_error);
    printf("model_sr %.0f\n", minfo.sample_rate_hz);
    printf("model_loudness_db %.2f\n", minfo.loudness_db);

#ifdef CONFIG_ESP_NAM_CAB_IR
    ir_store_info_t irinfo = {};
    ir_store_get_info(&irinfo);
    printf("cab_ir_self_test %s (max_abs_err %.7f)\n", irinfo.self_test_ok ? "pass" : "fail", irinfo.self_test_max_err);
    printf("ir %s\n", irinfo.name);
    printf("ir_loading %d\n", irinfo.loading ? 1 : 0);
    printf("ir_taps %lu\n", static_cast<unsigned long>(irinfo.active_taps));
    printf("ir_max_taps %d\n", CAB_IR_MAX_TAPS);
    printf("ir_wav_sr %.0f\n", irinfo.wav_sample_rate_hz);
    printf("ir_resampled %d\n", irinfo.resampled ? 1 : 0);
    printf("ir_sram %d\n", irinfo.in_sram ? 1 : 0);
    printf("ir_norm_db %.2f\n", irinfo.norm_gain_db);
#else
    printf("cab_ir disabled\n");
#endif
    return 0;
}

#ifdef CONFIG_ESP_NAM_SDCARD
static int cmd_sd(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return sdcard_console_report();
}
#endif

#ifdef CONFIG_ESP_NAM_REMOTE_LOAD
static int cmd_remote(int argc, char **argv)
{
    if (argc == 1 || (argc == 2 && strcasecmp(argv[1], "status") == 0)) {
        return remote_load_console_status();
    }
    if (argc == 2 && (strcasecmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0 || strcasecmp(argv[1], "start") == 0)) {
        return remote_load_set_sync(true);
    }
    if (argc == 2 && (strcasecmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0 || strcasecmp(argv[1], "stop") == 0)) {
        return remote_load_set_sync(false);
    }
    printf("remote [on|off|status]\n");
    return 1;
}
#endif

static int cmd_models(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return model_store_list();
}

static int cmd_model(int argc, char **argv)
{
    if (argc == 1) {
        return model_store_load(nullptr);
    }
    char joined[MODEL_STORE_NAME_MAX + 1] = "";
    size_t pos = 0;
    for (int i = 1; i < argc; ++i) {
        const int written = snprintf(joined + pos, sizeof(joined) - pos, "%s%s", (i > 1) ? " " : "", argv[i]);
        if (written < 0 || static_cast<size_t>(written) >= sizeof(joined) - pos) {
            printf("model name too long (max %d chars)\n", MODEL_STORE_NAME_MAX);
            return 1;
        }
        pos += static_cast<size_t>(written);
    }
    return model_store_load(joined);
}

#ifdef CONFIG_ESP_NAM_CAB_IR
static int cmd_irs(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return ir_store_list();
}

static int cmd_ir(int argc, char **argv)
{
    if (argc == 1) {
        return ir_store_load(nullptr);
    }
    if (argc == 2) {
        if (strcasecmp(argv[1], "on") == 0) {
            audio_task_set_ir_enabled(1);
            dsp_settings_UpdateIrEnabled(1);
            return ir_store_load(nullptr);
        }
        if (strcasecmp(argv[1], "off") == 0 || strcasecmp(argv[1], "mute") == 0) {
            audio_task_set_ir_enabled(0);
            dsp_settings_UpdateIrEnabled(0);
            return ir_store_load(nullptr);
        }
        if (strcasecmp(argv[1], "none") == 0 || strcasecmp(argv[1], "clear") == 0) {
            return ir_store_load("none");
        }
    }
    char joined[IR_STORE_NAME_MAX + 1] = "";
    size_t pos = 0;
    for (int i = 1; i < argc; ++i) {
        const int written = snprintf(joined + pos, sizeof(joined) - pos, "%s%s", (i > 1) ? " " : "", argv[i]);
        if (written < 0 || static_cast<size_t>(written) >= sizeof(joined) - pos) {
            printf("ir filename too long (max %d chars)\n", IR_STORE_NAME_MAX);
            return 1;
        }
        pos += static_cast<size_t>(written);
    }
    audio_task_set_ir_enabled(1);
    dsp_settings_UpdateIrEnabled(1);
    return ir_store_load(joined);
}
#endif /* CONFIG_ESP_NAM_CAB_IR */

void console_start(void)
{
    const esp_console_cmd_t audio = {
        .command = "audio",
        .help = "Query or set dynamic I2S/USB audio routing, USB input channel (1/2), or USB volume (0..100)",
        .hint = "[in <i2s|usb> | out <i2s|usb> | ch <1|2> | vol <0..100>]",
        .func = cmd_audio,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t gain = {
        .command = "gain",
        .help = "Input gain in dB, -20 to 20 (saved in NVS)",
        .hint = "<dB>",
        .func = cmd_gain,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t outgain = {
        .command = "outgain",
        .help = "Output trim gain in dB, -20 to 20 (added to loudness normalization, saved in NVS)",
        .hint = "<dB>",
        .func = cmd_outgain,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t bypass = {
        .command = "bypass",
        .help = "1 copies input to output dry; 0 runs active DSP chain",
        .hint = "<0|1>",
        .func = cmd_bypass,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t slim = {
        .command = "slim",
        .help = "SlimmableContainer submodel size: 'lite' (0.0, 3ch) or 'full' (1.0, 8ch)",
        .hint = "[lite|full|0.0..1.0]",
        .func = cmd_slim,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t stats = {
        .command = "stats",
        .help = "Blocks, NAM cycles, missed deadlines, CPU, latency, peak levels (or 'stats reset')",
        .hint = "[reset]",
        .func = cmd_stats,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t models = {
        .command = "models",
        .help = "List .nam and .namb amp models on /sdcard",
        .hint = nullptr,
        .func = cmd_models,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t model = {
        .command = "model",
        .help = "Load .nam/.namb model by filename or index, query status, or 'none' to clear",
        .hint = "[<file.nam|index|none>]",
        .func = cmd_model,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };

    ESP_ERROR_CHECK(esp_console_cmd_register(&audio));
    ESP_ERROR_CHECK(esp_console_cmd_register(&gain));
    ESP_ERROR_CHECK(esp_console_cmd_register(&outgain));

#ifdef CONFIG_ESP_NAM_NOISE_GATE
    const esp_console_cmd_t gate = {
        .command = "gate",
        .help = "Input noise gate ahead of NAM. Threshold -80 to -20 dB (saved in NVS)",
        .hint = "<dB> [release_ms] | on | off",
        .func = cmd_gate,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&gate));
#endif

#ifdef CONFIG_ESP_NAM_TONE_EQ
    const esp_console_cmd_t eq = {
        .command = "eq",
        .help = "Post-NAM 3-band EQ (esp_ae_eq). Dials 0.0..10.0 (-12..+12 dB, 5.0=flat, saved in NVS)",
        .hint = "[<bass> <mid> <treble> | flat | on | off]",
        .func = cmd_eq,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&eq));
#endif

    ESP_ERROR_CHECK(esp_console_cmd_register(&slim));
    ESP_ERROR_CHECK(esp_console_cmd_register(&bypass));

#ifdef CONFIG_ESP_NAM_CODEC
    const esp_console_cmd_t hw_bypass = {
        .command = "hw_bypass",
        .help = "1 routes ES8388 post-PGA analog input directly to output mixer",
        .hint = "<0|1>",
        .func = cmd_hw_bypass,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&hw_bypass));
#endif

    ESP_ERROR_CHECK(esp_console_cmd_register(&stats));

#ifdef CONFIG_ESP_NAM_SDCARD
    const esp_console_cmd_t sd = {
        .command = "sd",
        .help = "Mount microSD on SDMMC Slot 0 and list /sdcard files",
        .hint = nullptr,
        .func = cmd_sd,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&sd));
#endif

    ESP_ERROR_CHECK(esp_console_cmd_register(&models));
    ESP_ERROR_CHECK(esp_console_cmd_register(&model));

#ifdef CONFIG_ESP_NAM_CAB_IR
    const esp_console_cmd_t irs = {
        .command = "irs",
        .help = "List .wav Cabinet Impulse Response files on /sdcard",
        .hint = nullptr,
        .func = cmd_irs,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t ir = {
        .command = "ir",
        .help = "Load .wav Cabinet IR by filename or index, 'on'/'off' to toggle, or 'none' to clear",
        .hint = "[<file.wav|index|on|off|none>]",
        .func = cmd_ir,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&irs));
    ESP_ERROR_CHECK(esp_console_cmd_register(&ir));
#endif

#ifdef CONFIG_ESP_NAM_REMOTE_LOAD
    const esp_console_cmd_t remote = {
        .command = "remote",
        .help = "Enter or exit Web SoftAP Remote Load State (http://192.168.4.1) to upload .nam/.namb/.wav",
        .hint = "[on|off|status]",
        .func = cmd_remote,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&remote));
#endif

    esp_console_repl_t *repl = nullptr;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "nam> ";
    repl_config.task_stack_size = 8192;
    repl_config.task_priority = 2;
    repl_config.task_core_id = 0;
    const esp_err_t repl_err = esp_console_new_repl_stdio(&repl_config, &repl);
    if (repl_err != ESP_OK) {
        ESP_LOGE(TAG, "console repl failed: %s", esp_err_to_name(repl_err));
        return;
    }
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
