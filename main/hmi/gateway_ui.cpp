#include "hmi/gateway_ui.h"

#include "audio_task.h"
#include "board_audio.h"
#include "esp_lv_adapter.h"
#include "model_store.h"
#include "sdcard.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <strings.h>

static constexpr int kMeterSegments = 24;
static constexpr float kMeterMinDb = -60.0f;
static constexpr float kMeterMaxDb = 0.0f;

struct MeterColumn {
    lv_obj_t *segs[kMeterSegments];
    lv_obj_t *db_label;
    int last_lit;
    int last_db_tenths;
};

static MeterColumn s_in_meter = {};
static MeterColumn s_out_meter = {};
static lv_obj_t *s_bypass_btn = nullptr;
static lv_obj_t *s_bypass_title = nullptr;
static lv_obj_t *s_bypass_sub = nullptr;
static lv_obj_t *s_sd_btn = nullptr;
static lv_obj_t *s_sd_label = nullptr;
static lv_obj_t *s_model_detail_label = nullptr;
static lv_obj_t *s_telemetry_label = nullptr;

/* NAM Model Selector Bar widgets */
static lv_obj_t *s_nam_field_btn = nullptr;
static lv_obj_t *s_nam_name_label = nullptr;
static lv_obj_t *s_nam_arch_label = nullptr;
static lv_obj_t *s_nam_loud_label = nullptr;

/* NAM File Browser Modal widgets */
static lv_obj_t *s_modal_backdrop = nullptr;
static lv_obj_t *s_modal_list = nullptr;
static lv_obj_t *s_modal_count_label = nullptr;
static char s_modal_files[MODEL_STORE_MAX_FILES][MODEL_STORE_NAME_MAX + 1];
static int s_modal_file_count = 0;

static int s_last_bypass = -1;
static char s_last_sd_text[64] = "";
static char s_last_nam_text[192] = "";
static char s_last_detail_text[192] = "";
static char s_last_arch_text[32] = "";
static char s_last_loud_text[32] = "";
static uint32_t s_nam_border_hex = 0;
static uint32_t s_tick_div = 0;

static lv_color_t seg_on_color(int idx)
{
    if (idx >= 22) {
        return lv_color_hex(0xFF5A5A);
    }
    if (idx >= 19) {
        return lv_color_hex(0x5CC8FF);
    }
    return lv_color_hex(0x2EA8FF);
}

static void build_meter_column(lv_obj_t *parent, int x, const char *title, MeterColumn *out)
{
    lv_obj_t *col = lv_obj_create(parent);
    lv_obj_set_pos(col, x, 14);
    lv_obj_set_size(col, 62, 572);
    lv_obj_set_scrollable(col, false);
    lv_obj_set_style_bg_color(col, lv_color_hex(0x13161C), 0);
    lv_obj_set_style_bg_opa(col, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(col, lv_color_hex(0x252B37), 0);
    lv_obj_set_style_border_width(col, 1, 0);
    lv_obj_set_style_radius(col, 14, 0);
    lv_obj_set_style_pad_all(col, 8, 0);
    lv_obj_set_style_pad_row(col, 4, 0);
    lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(col, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *hdr = lv_label_create(col);
    lv_label_set_text(hdr, title);
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(hdr, lv_color_hex(0x8A94A6), 0);

    lv_obj_t *led_box = lv_obj_create(col);
    lv_obj_set_size(led_box, 44, 488);
    lv_obj_set_scrollable(led_box, false);
    lv_obj_set_style_bg_color(led_box, lv_color_hex(0x0D0F13), 0);
    lv_obj_set_style_bg_opa(led_box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(led_box, 0, 0);
    lv_obj_set_style_radius(led_box, 8, 0);
    lv_obj_set_style_pad_all(led_box, 5, 0);
    lv_obj_set_style_pad_row(led_box, 4, 0);
    lv_obj_set_flex_flow(led_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(led_box, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    /* Create top-to-bottom so segs[kMeterSegments - 1] is 0 dB and segs[0] is -60 dB. */
    for (int top_i = 0; top_i < kMeterSegments; top_i++) {
        const int idx = (kMeterSegments - 1) - top_i;
        lv_obj_t *seg = lv_obj_create(led_box);
        lv_obj_set_size(seg, 32, 15);
        lv_obj_set_scrollable(seg, false);
        lv_obj_set_style_bg_color(seg, lv_color_hex(0x1A222E), 0);
        lv_obj_set_style_bg_opa(seg, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(seg, 0, 0);
        lv_obj_set_style_radius(seg, 3, 0);
        out->segs[idx] = seg;
    }

    lv_obj_t *db = lv_label_create(col);
    lv_label_set_text(db, "-inf");
    lv_obj_set_style_text_font(db, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(db, lv_color_hex(0x8A94A6), 0);
    out->db_label = db;
    out->last_lit = -1;
    out->last_db_tenths = -9999;
}

static void update_meter(MeterColumn *m, float db)
{
    int lit = 0;
    if (db > kMeterMinDb) {
        const float norm = (db - kMeterMinDb) / (kMeterMaxDb - kMeterMinDb);
        lit = static_cast<int>(lroundf(norm * kMeterSegments));
        if (lit < 1) {
            lit = 1;
        } else if (lit > kMeterSegments) {
            lit = kMeterSegments;
        }
    }

    if (lit != m->last_lit) {
        for (int i = 0; i < kMeterSegments; i++) {
            const lv_color_t c = (i < lit) ? seg_on_color(i) : lv_color_hex(0x1A222E);
            lv_obj_set_style_bg_color(m->segs[i], c, 0);
        }
        m->last_lit = lit;
    }

    const int tenths = db <= -90.0f ? -1000 : static_cast<int>(lroundf(db * 10.0f));
    if (tenths != m->last_db_tenths && (tenths == -1000 || std::abs(tenths - m->last_db_tenths) >= 5)) {
        char buf[16];
        if (tenths == -1000) {
            snprintf(buf, sizeof(buf), "-inf");
        } else {
            snprintf(buf, sizeof(buf), "%.1f", db);
        }
        lv_label_set_text(m->db_label, buf);
        m->last_db_tenths = tenths;
    }
}

static void apply_bypass_visual(int bypass)
{
    if (bypass == s_last_bypass || s_bypass_btn == nullptr) {
        return;
    }
    s_last_bypass = bypass;
    if (bypass != 0) {
        lv_obj_set_style_bg_color(s_bypass_btn, lv_color_hex(0x163452), 0);
        lv_obj_set_style_border_color(s_bypass_btn, lv_color_hex(0x2EA8FF), 0);
        lv_label_set_text(s_bypass_title, "BYPASS: ON");
        lv_label_set_text(s_bypass_sub, "Dry I2S Passthrough");
    } else {
        lv_obj_set_style_bg_color(s_bypass_btn, lv_color_hex(0x1D2430), 0);
        lv_obj_set_style_border_color(s_bypass_btn, lv_color_hex(0x5CC8FF), 0);
        lv_label_set_text(s_bypass_title, "BYPASS: OFF");
        lv_label_set_text(s_bypass_sub, "Active Chain (Noise Gate + Gain)");
    }
}

static void on_bypass_clicked(lv_event_t *e)
{
    (void)e;
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    const int next = stats.bypass ? 0 : 1;
    audio_task_set_bypass(next);
    apply_bypass_visual(next);
}

static void on_sd_clicked(lv_event_t *e)
{
    (void)e;
    sdcard_request_refresh();
}

static void close_nam_modal(void)
{
    if (s_modal_backdrop != nullptr) {
        lv_obj_set_hidden(s_modal_backdrop, true);
    }
}

static void on_modal_item_clicked(lv_event_t *e)
{
    const intptr_t idx = reinterpret_cast<intptr_t>(lv_event_get_user_data(e));
    if (idx >= 0 && idx < s_modal_file_count) {
        (void)model_store_request_load(s_modal_files[idx]);
    }
    close_nam_modal();
}

static void populate_nam_modal(void)
{
    if (s_modal_list == nullptr) {
        return;
    }
    lv_obj_clean(s_modal_list);

    s_modal_file_count = model_store_scan_files(s_modal_files, MODEL_STORE_MAX_FILES);
    sdcard_request_refresh();

    if (s_modal_file_count < 0) {
        lv_label_set_text(s_modal_count_label, "SD absent");
        lv_obj_t *empty = lv_label_create(s_modal_list);
        lv_label_set_text(empty, "MicroSD card not detected. Insert FAT32 card and tap Rescan.");
        lv_obj_set_style_text_font(empty, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(empty, lv_color_hex(0xFF7A7A), 0);
        return;
    }

    char cnt_buf[32];
    snprintf(cnt_buf, sizeof(cnt_buf), "%d file%s", s_modal_file_count, s_modal_file_count == 1 ? "" : "s");
    lv_label_set_text(s_modal_count_label, cnt_buf);

    if (s_modal_file_count == 0) {
        lv_obj_t *empty = lv_label_create(s_modal_list);
        lv_label_set_text(empty, "No .nam or .namb files found in /sdcard root.");
        lv_obj_set_style_text_font(empty, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(empty, lv_color_hex(0x8A94A6), 0);
        return;
    }

    model_store_info_t cur = {};
    model_store_get_info(&cur);

    for (int i = 0; i < s_modal_file_count; ++i) {
        const bool active = cur.loaded && (strcasecmp(cur.name, s_modal_files[i]) == 0);
        lv_obj_t *row = lv_button_create(s_modal_list);
        lv_obj_set_size(row, 668, 50);
        lv_obj_set_style_bg_color(row, active ? lv_color_hex(0x163452) : lv_color_hex(0x10141C), 0);
        lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(row, active ? lv_color_hex(0x2EA8FF) : lv_color_hex(0x252D3C), 0);
        lv_obj_set_style_border_width(row, 1, 0);
        lv_obj_set_style_radius(row, 10, 0);
        lv_obj_set_style_shadow_width(row, 0, 0);
        lv_obj_set_style_pad_hor(row, 14, 0);
        lv_obj_add_event_cb(row, on_modal_item_clicked, LV_EVENT_CLICKED, reinterpret_cast<void *>(static_cast<intptr_t>(i)));

        lv_obj_t *lbl = lv_label_create(row);
        lv_label_set_text_fmt(lbl, "%s  %s", active ? LV_SYMBOL_OK : LV_SYMBOL_AUDIO, s_modal_files[i]);
        lv_obj_set_width(lbl, 636);
        lv_label_set_long_mode(lbl, LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_font(lbl, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(lbl, active ? lv_color_hex(0xFFFFFF) : lv_color_hex(0xD8E2F0), 0);
        lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 0, 0);
    }
}

static void on_nam_browse_clicked(lv_event_t *e)
{
    (void)e;
    if (s_modal_backdrop == nullptr) {
        return;
    }
    populate_nam_modal();
    lv_obj_set_hidden(s_modal_backdrop, false);
}

static void on_modal_rescan_clicked(lv_event_t *e)
{
    (void)e;
    populate_nam_modal();
}

static void on_modal_close_clicked(lv_event_t *e)
{
    (void)e;
    close_nam_modal();
}

static void on_modal_backdrop_clicked(lv_event_t *e)
{
    if (lv_event_get_target_obj(e) == s_modal_backdrop) {
        close_nam_modal();
    }
}

static void on_nam_prev_clicked(lv_event_t *e)
{
    (void)e;
    (void)model_store_request_step(-1);
}

static void on_nam_next_clicked(lv_event_t *e)
{
    (void)e;
    (void)model_store_request_step(1);
}

static void on_nam_clear_clicked(lv_event_t *e)
{
    (void)e;
    (void)model_store_request_load("none");
}

static lv_obj_t *create_bar_icon_btn(lv_obj_t *parent, int w, int h, const char *symbol, lv_event_cb_t cb)
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_style_bg_color(btn, lv_color_hex(0x181E29), 0);
    lv_obj_set_style_bg_color(btn, lv_color_hex(0x233852), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(btn, lv_color_hex(0x2A3344), 0);
    lv_obj_set_style_border_width(btn, 1, 0);
    lv_obj_set_style_radius(btn, 10, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, nullptr);

    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, symbol);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(lbl, lv_color_hex(0xD8E2F0), 0);
    lv_obj_center(lbl);
    return btn;
}

static void update_nam_bar_state(void)
{
    model_store_info_t info = {};
    model_store_get_info(&info);

    char name_buf[192];
    char detail_buf[192];
    char arch_buf[32];
    char loud_buf[32];
    uint32_t border_hex = 0x262F3F;
    uint32_t text_hex = 0x8A94A6;

    if (info.loading) {
        snprintf(name_buf, sizeof(name_buf), "Loading %s", info.pending_name);
        snprintf(detail_buf, sizeof(detail_buf), "Parsing & prewarming %s on background worker...", info.pending_name);
        snprintf(arch_buf, sizeof(arch_buf), "LOADING");
        snprintf(loud_buf, sizeof(loud_buf), "PSRAM");
        border_hex = 0x5CC8FF;
        text_hex = 0x8CCBFF;
    } else if (info.loaded) {
        snprintf(name_buf, sizeof(name_buf), "%s", info.name);
        snprintf(detail_buf, sizeof(detail_buf),
                 "%s  |  %d ch  |  %.0f Hz  |  Loudness %.1f dB  |  %.0f ms  |  PSRAM %.1f MB free",
                 info.architecture, info.channels, info.sample_rate_hz > 0.0 ? info.sample_rate_hz : 48000.0,
                 info.loudness_db, info.load_ms, static_cast<double>(info.heap_spiram_free) / (1024.0 * 1024.0));
        if (info.is_slimmable) {
            snprintf(arch_buf, sizeof(arch_buf), "A2 %dch", info.channels);
        } else if (info.channels > 0) {
            snprintf(arch_buf, sizeof(arch_buf), "%.10s %d", info.architecture, info.channels);
        } else {
            snprintf(arch_buf, sizeof(arch_buf), "%.14s", info.architecture);
        }
        if (info.has_loudness) {
            snprintf(loud_buf, sizeof(loud_buf), "%.1f dB", info.loudness_db);
        } else {
            snprintf(loud_buf, sizeof(loud_buf), "0.0 dB");
        }
        border_hex = 0x2EA8FF;
        text_hex = 0xF2F6FA;
    } else if (info.has_error) {
        snprintf(name_buf, sizeof(name_buf), "Error: %s", info.error_msg);
        snprintf(detail_buf, sizeof(detail_buf), "Model rejected: %s", info.error_msg);
        snprintf(arch_buf, sizeof(arch_buf), "ERROR");
        snprintf(loud_buf, sizeof(loud_buf), "--");
        border_hex = 0xE05252;
        text_hex = 0xFF8080;
    } else {
        snprintf(name_buf, sizeof(name_buf), "Select NAM Model...");
        snprintf(detail_buf, sizeof(detail_buf), "No NAM model loaded  |  Tap folder or < > to load from /sdcard");
        snprintf(arch_buf, sizeof(arch_buf), "NO MODEL");
        snprintf(loud_buf, sizeof(loud_buf), "BYPASS");
    }

    if (strcmp(name_buf, s_last_nam_text) != 0) {
        snprintf(s_last_nam_text, sizeof(s_last_nam_text), "%s", name_buf);
        lv_label_set_text(s_nam_name_label, name_buf);
        lv_obj_set_style_text_color(s_nam_name_label, lv_color_hex(text_hex), 0);
    }
    if (border_hex != s_nam_border_hex) {
        s_nam_border_hex = border_hex;
        lv_obj_set_style_border_color(s_nam_field_btn, lv_color_hex(border_hex), 0);
    }
    if (strcmp(detail_buf, s_last_detail_text) != 0) {
        snprintf(s_last_detail_text, sizeof(s_last_detail_text), "%s", detail_buf);
        lv_label_set_text(s_model_detail_label, detail_buf);
    }
    if (strcmp(arch_buf, s_last_arch_text) != 0) {
        snprintf(s_last_arch_text, sizeof(s_last_arch_text), "%s", arch_buf);
        lv_label_set_text(s_nam_arch_label, arch_buf);
    }
    if (strcmp(loud_buf, s_last_loud_text) != 0) {
        snprintf(s_last_loud_text, sizeof(s_last_loud_text), "%s", loud_buf);
        lv_label_set_text(s_nam_loud_label, loud_buf);
    }
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);

    update_meter(&s_in_meter, stats.input_peak_db);
    update_meter(&s_out_meter, stats.output_peak_db);
    apply_bypass_visual(stats.bypass);

    s_tick_div++;
    if ((s_tick_div % 5u) == 1u) {
        update_nam_bar_state();

        sdcard_status_t sd = {};
        sdcard_get_cached_status(&sd);
        char sd_buf[64];
        if (sd.probing) {
            snprintf(sd_buf, sizeof(sd_buf), "SD: Scanning...");
        } else if (sd.mounted) {
            const double gb = static_cast<double>(sd.total_bytes) / (1024.0 * 1024.0 * 1024.0);
            if (gb >= 1.0) {
                snprintf(sd_buf, sizeof(sd_buf), "SD: %.1f GB (%lu files)", gb,
                         static_cast<unsigned long>(sd.file_count));
            } else {
                snprintf(sd_buf, sizeof(sd_buf), "SD: %.0f MB (%lu files)",
                         static_cast<double>(sd.total_bytes) / (1024.0 * 1024.0),
                         static_cast<unsigned long>(sd.file_count));
            }
        } else {
            snprintf(sd_buf, sizeof(sd_buf), "SD: Absent (tap)");
        }
        if (strcmp(sd_buf, s_last_sd_text) != 0) {
            snprintf(s_last_sd_text, sizeof(s_last_sd_text), "%s", sd_buf);
            lv_label_set_text(s_sd_label, sd_buf);
            lv_obj_set_style_border_color(s_sd_btn,
                                          sd.mounted ? lv_color_hex(0x2EA8FF) : lv_color_hex(0x323A4A), 0);
        }

        char tel[128];
        snprintf(tel, sizeof(tel), "Blocks: %lu   |   IO Errors: %lu   |   Missed: %lu   |   Gate: %s",
                 static_cast<unsigned long>(stats.blocks), static_cast<unsigned long>(stats.io_errors),
                 static_cast<unsigned long>(stats.missed), stats.gate_open ? "OPEN" : "CLOSED");
        lv_label_set_text(s_telemetry_label, tel);
    }
}

static void build_nam_selector_bar(lv_obj_t *rack)
{
    lv_obj_t *bar = lv_obj_create(rack);
    lv_obj_set_pos(bar, 0, 452);
    lv_obj_set_size(bar, 806, 76);
    lv_obj_set_scrollable(bar, false);
    lv_obj_set_style_bg_color(bar, lv_color_hex(0x101318), 0);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(bar, lv_color_hex(0x262D3B), 0);
    lv_obj_set_style_border_width(bar, 1, 0);
    lv_obj_set_style_radius(bar, 12, 0);
    lv_obj_set_style_pad_hor(bar, 12, 0);
    lv_obj_set_style_pad_ver(bar, 12, 0);
    lv_obj_set_style_pad_column(bar, 8, 0);
    lv_obj_set_flex_flow(bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    /* Amp head icon badge */
    lv_obj_t *amp_badge = lv_obj_create(bar);
    lv_obj_set_size(amp_badge, 66, 50);
    lv_obj_set_scrollable(amp_badge, false);
    lv_obj_set_style_bg_color(amp_badge, lv_color_hex(0x14263B), 0);
    lv_obj_set_style_bg_opa(amp_badge, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(amp_badge, lv_color_hex(0x2EA8FF), 0);
    lv_obj_set_style_border_width(amp_badge, 1, 0);
    lv_obj_set_style_radius(amp_badge, 10, 0);
    lv_obj_set_style_pad_all(amp_badge, 0, 0);

    lv_obj_t *amp_lbl = lv_label_create(amp_badge);
    lv_label_set_text(amp_lbl, LV_SYMBOL_AUDIO " NAM");
    lv_obj_set_style_text_font(amp_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(amp_lbl, lv_color_hex(0x5CC8FF), 0);
    lv_obj_center(amp_lbl);

    /* Folder browser, Prev <, Next > */
    (void)create_bar_icon_btn(bar, 50, 50, LV_SYMBOL_DIRECTORY, on_nam_browse_clicked);
    (void)create_bar_icon_btn(bar, 48, 50, LV_SYMBOL_LEFT, on_nam_prev_clicked);
    (void)create_bar_icon_btn(bar, 48, 50, LV_SYMBOL_RIGHT, on_nam_next_clicked);

    /* Active model filename field (tappable to open modal) */
    s_nam_field_btn = lv_button_create(bar);
    lv_obj_set_size(s_nam_field_btn, 360, 50);
    lv_obj_set_style_bg_color(s_nam_field_btn, lv_color_hex(0x0A0D12), 0);
    lv_obj_set_style_bg_opa(s_nam_field_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_nam_field_btn, lv_color_hex(0x262F3F), 0);
    lv_obj_set_style_border_width(s_nam_field_btn, 1, 0);
    lv_obj_set_style_radius(s_nam_field_btn, 10, 0);
    lv_obj_set_style_shadow_width(s_nam_field_btn, 0, 0);
    lv_obj_set_style_pad_hor(s_nam_field_btn, 14, 0);
    lv_obj_add_event_cb(s_nam_field_btn, on_nam_browse_clicked, LV_EVENT_CLICKED, nullptr);

    s_nam_name_label = lv_label_create(s_nam_field_btn);
    lv_label_set_text(s_nam_name_label, "Select NAM Model...");
    lv_obj_set_width(s_nam_name_label, 330);
    lv_label_set_long_mode(s_nam_name_label, LV_LABEL_LONG_SCROLL_CIRCULAR);
    lv_obj_set_style_text_font(s_nam_name_label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_nam_name_label, lv_color_hex(0x8A94A6), 0);
    lv_obj_align(s_nam_name_label, LV_ALIGN_LEFT_MID, 0, 0);

    /* Clear X button */
    (void)create_bar_icon_btn(bar, 48, 50, LV_SYMBOL_CLOSE, on_nam_clear_clicked);

    /* Right model architecture & loudness status pill */
    lv_obj_t *meta_pill = lv_obj_create(bar);
    lv_obj_set_size(meta_pill, 114, 50);
    lv_obj_set_scrollable(meta_pill, false);
    lv_obj_set_style_bg_color(meta_pill, lv_color_hex(0x141923), 0);
    lv_obj_set_style_bg_opa(meta_pill, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(meta_pill, lv_color_hex(0x262F3F), 0);
    lv_obj_set_style_border_width(meta_pill, 1, 0);
    lv_obj_set_style_radius(meta_pill, 10, 0);
    lv_obj_set_style_pad_all(meta_pill, 4, 0);
    lv_obj_set_style_pad_row(meta_pill, 2, 0);
    lv_obj_set_flex_flow(meta_pill, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(meta_pill, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    s_nam_arch_label = lv_label_create(meta_pill);
    lv_label_set_text(s_nam_arch_label, "NO MODEL");
    lv_obj_set_style_text_font(s_nam_arch_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_nam_arch_label, lv_color_hex(0x5CC8FF), 0);

    s_nam_loud_label = lv_label_create(meta_pill);
    lv_label_set_text(s_nam_loud_label, "BYPASS");
    lv_obj_set_style_text_font(s_nam_loud_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_nam_loud_label, lv_color_hex(0x8A94A6), 0);
}

static void build_nam_browser_modal(lv_obj_t *scr)
{
    s_modal_backdrop = lv_obj_create(scr);
    lv_obj_set_pos(s_modal_backdrop, 0, 0);
    lv_obj_set_size(s_modal_backdrop, 1024, 600);
    lv_obj_set_scrollable(s_modal_backdrop, false);
    lv_obj_set_style_bg_color(s_modal_backdrop, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_modal_backdrop, LV_OPA_70, 0);
    lv_obj_set_style_border_width(s_modal_backdrop, 0, 0);
    lv_obj_set_style_radius(s_modal_backdrop, 0, 0);
    lv_obj_set_hidden(s_modal_backdrop, true);
    lv_obj_add_event_cb(s_modal_backdrop, on_modal_backdrop_clicked, LV_EVENT_CLICKED, nullptr);

    lv_obj_t *card = lv_obj_create(s_modal_backdrop);
    lv_obj_set_size(card, 728, 488);
    lv_obj_center(card);
    lv_obj_set_scrollable(card, false);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x161A22), 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(0x2EA8FF), 0);
    lv_obj_set_style_border_width(card, 2, 0);
    lv_obj_set_style_radius(card, 16, 0);
    lv_obj_set_style_pad_all(card, 18, 0);

    lv_obj_t *top = lv_obj_create(card);
    lv_obj_set_pos(top, 0, 0);
    lv_obj_set_size(top, 688, 48);
    lv_obj_set_scrollable(top, false);
    lv_obj_set_style_bg_opa(top, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(top, 0, 0);
    lv_obj_set_style_pad_all(top, 0, 0);

    lv_obj_t *hdr = lv_label_create(top);
    lv_label_set_text(hdr, LV_SYMBOL_DIRECTORY "  Select NAM Model (/sdcard)");
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(hdr, lv_color_hex(0xF2F6FA), 0);
    lv_obj_align(hdr, LV_ALIGN_LEFT_MID, 0, 0);

    s_modal_count_label = lv_label_create(top);
    lv_label_set_text(s_modal_count_label, "0 files");
    lv_obj_set_style_text_font(s_modal_count_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_modal_count_label, lv_color_hex(0x8A94A6), 0);
    lv_obj_align(s_modal_count_label, LV_ALIGN_RIGHT_MID, -172, 0);

    lv_obj_t *rescan_btn = lv_button_create(top);
    lv_obj_set_size(rescan_btn, 108, 42);
    lv_obj_align(rescan_btn, LV_ALIGN_RIGHT_MID, -52, 0);
    lv_obj_set_style_bg_color(rescan_btn, lv_color_hex(0x1B2432), 0);
    lv_obj_set_style_border_color(rescan_btn, lv_color_hex(0x2EA8FF), 0);
    lv_obj_set_style_border_width(rescan_btn, 1, 0);
    lv_obj_set_style_radius(rescan_btn, 10, 0);
    lv_obj_set_style_shadow_width(rescan_btn, 0, 0);
    lv_obj_add_event_cb(rescan_btn, on_modal_rescan_clicked, LV_EVENT_CLICKED, nullptr);

    lv_obj_t *rescan_lbl = lv_label_create(rescan_btn);
    lv_label_set_text(rescan_lbl, LV_SYMBOL_REFRESH " Rescan");
    lv_obj_set_style_text_font(rescan_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(rescan_lbl, lv_color_hex(0xD8E2F0), 0);
    lv_obj_center(rescan_lbl);

    lv_obj_t *close_btn = create_bar_icon_btn(top, 42, 42, LV_SYMBOL_CLOSE, on_modal_close_clicked);
    lv_obj_align(close_btn, LV_ALIGN_RIGHT_MID, 0, 0);

    s_modal_list = lv_obj_create(card);
    lv_obj_set_pos(s_modal_list, 0, 58);
    lv_obj_set_size(s_modal_list, 688, 390);
    lv_obj_set_scroll_dir(s_modal_list, LV_DIR_VER);
    lv_obj_set_style_bg_color(s_modal_list, lv_color_hex(0x0D1016), 0);
    lv_obj_set_style_bg_opa(s_modal_list, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_modal_list, lv_color_hex(0x232A38), 0);
    lv_obj_set_style_border_width(s_modal_list, 1, 0);
    lv_obj_set_style_radius(s_modal_list, 12, 0);
    lv_obj_set_style_pad_all(s_modal_list, 8, 0);
    lv_obj_set_style_pad_row(s_modal_list, 6, 0);
    lv_obj_set_flex_flow(s_modal_list, LV_FLEX_FLOW_COLUMN);
}

void gateway_ui_init(lv_display_t *disp)
{
    if (disp == nullptr) {
        return;
    }
    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return;
    }

    lv_obj_t *scr = lv_display_get_screen_active(disp);
    lv_obj_set_scrollable(scr, false);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0D0F12), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    build_meter_column(scr, 14, "IN", &s_in_meter);
    build_meter_column(scr, 948, "OUT", &s_out_meter);

    /* Center rack processor body */
    lv_obj_t *rack = lv_obj_create(scr);
    lv_obj_set_pos(rack, 88, 14);
    lv_obj_set_size(rack, 848, 572);
    lv_obj_set_scrollable(rack, false);
    lv_obj_set_style_bg_color(rack, lv_color_hex(0x171A21), 0);
    lv_obj_set_style_bg_opa(rack, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(rack, lv_color_hex(0x282E3B), 0);
    lv_obj_set_style_border_width(rack, 1, 0);
    lv_obj_set_style_radius(rack, 16, 0);
    lv_obj_set_style_pad_all(rack, 20, 0);

    /* Header bar */
    lv_obj_t *header = lv_obj_create(rack);
    lv_obj_set_pos(header, 0, 0);
    lv_obj_set_size(header, 806, 50);
    lv_obj_set_scrollable(header, false);
    lv_obj_set_style_bg_opa(header, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_pad_all(header, 0, 0);

    /* SD status badge (top-left, clickable to re-probe) */
    s_sd_btn = lv_button_create(header);
    lv_obj_set_size(s_sd_btn, 236, 40);
    lv_obj_align(s_sd_btn, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_style_bg_color(s_sd_btn, lv_color_hex(0x101318), 0);
    lv_obj_set_style_bg_opa(s_sd_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_sd_btn, lv_color_hex(0x323A4A), 0);
    lv_obj_set_style_border_width(s_sd_btn, 1, 0);
    lv_obj_set_style_radius(s_sd_btn, 10, 0);
    lv_obj_set_style_shadow_width(s_sd_btn, 0, 0);
    lv_obj_add_event_cb(s_sd_btn, on_sd_clicked, LV_EVENT_CLICKED, nullptr);

    s_sd_label = lv_label_create(s_sd_btn);
    lv_label_set_text(s_sd_label, "SD: Scanning...");
    lv_obj_set_style_text_font(s_sd_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_sd_label, lv_color_hex(0xD8E2F0), 0);
    lv_obj_center(s_sd_label);

    /* Centered GATEWAY title */
    lv_obj_t *title = lv_label_create(header);
    lv_label_set_text(title, "GATEWAY");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0xF2F6FA), 0);
    lv_obj_set_style_text_letter_space(title, 6, 0);
    lv_obj_align(title, LV_ALIGN_CENTER, 0, 0);

    /* Right audio engine badge */
    lv_obj_t *rate_pill = lv_obj_create(header);
    lv_obj_set_size(rate_pill, 196, 40);
    lv_obj_align(rate_pill, LV_ALIGN_RIGHT_MID, 0, 0);
    lv_obj_set_scrollable(rate_pill, false);
    lv_obj_set_style_bg_color(rate_pill, lv_color_hex(0x101318), 0);
    lv_obj_set_style_bg_opa(rate_pill, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(rate_pill, lv_color_hex(0x252B37), 0);
    lv_obj_set_style_border_width(rate_pill, 1, 0);
    lv_obj_set_style_radius(rate_pill, 10, 0);

    lv_obj_t *rate_lbl = lv_label_create(rate_pill);
    lv_label_set_text(rate_lbl, "48 kHz  |  3.27 ms");
    lv_obj_set_style_text_font(rate_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(rate_lbl, lv_color_hex(0x8A94A6), 0);
    lv_obj_center(rate_lbl);

    /* Main control well (rotary knobs join in M4/M6) */
    lv_obj_t *well = lv_obj_create(rack);
    lv_obj_set_pos(well, 0, 62);
    lv_obj_set_size(well, 806, 376);
    lv_obj_set_scrollable(well, false);
    lv_obj_set_style_bg_color(well, lv_color_hex(0x11141A), 0);
    lv_obj_set_style_bg_opa(well, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(well, lv_color_hex(0x222834), 0);
    lv_obj_set_style_border_width(well, 1, 0);
    lv_obj_set_style_radius(well, 14, 0);

    s_bypass_btn = lv_button_create(well);
    lv_obj_set_size(s_bypass_btn, 340, 112);
    lv_obj_align(s_bypass_btn, LV_ALIGN_CENTER, 0, -34);
    lv_obj_set_style_bg_color(s_bypass_btn, lv_color_hex(0x163452), 0);
    lv_obj_set_style_bg_opa(s_bypass_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_bypass_btn, lv_color_hex(0x2EA8FF), 0);
    lv_obj_set_style_border_width(s_bypass_btn, 2, 0);
    lv_obj_set_style_radius(s_bypass_btn, 16, 0);
    lv_obj_set_style_shadow_width(s_bypass_btn, 0, 0);
    lv_obj_set_flex_flow(s_bypass_btn, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_bypass_btn, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(s_bypass_btn, 6, 0);
    lv_obj_add_event_cb(s_bypass_btn, on_bypass_clicked, LV_EVENT_CLICKED, nullptr);

    s_bypass_title = lv_label_create(s_bypass_btn);
    lv_label_set_text(s_bypass_title, "BYPASS: ON");
    lv_obj_set_style_text_font(s_bypass_title, &lv_font_montserrat_22, 0);
    lv_obj_set_style_text_color(s_bypass_title, lv_color_hex(0xF2F6FA), 0);

    s_bypass_sub = lv_label_create(s_bypass_btn);
    lv_label_set_text(s_bypass_sub, "Dry I2S Passthrough");
    lv_obj_set_style_text_font(s_bypass_sub, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_bypass_sub, lv_color_hex(0x8CCBFF), 0);

    s_model_detail_label = lv_label_create(well);
    lv_label_set_text(s_model_detail_label, "No NAM model loaded  |  Tap folder or < > to load from /sdcard");
    lv_obj_set_width(s_model_detail_label, 760);
    lv_label_set_long_mode(s_model_detail_label, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_align(s_model_detail_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_model_detail_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_model_detail_label, lv_color_hex(0x9BB2CC), 0);
    lv_obj_align(s_model_detail_label, LV_ALIGN_CENTER, 0, 56);

    s_telemetry_label = lv_label_create(well);
    lv_label_set_text(s_telemetry_label, "Blocks: 0   |   IO Errors: 0   |   Missed: 0   |   Gate: OPEN");
    lv_obj_set_style_text_font(s_telemetry_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_telemetry_label, lv_color_hex(0x7E899B), 0);
    lv_obj_align(s_telemetry_label, LV_ALIGN_BOTTOM_MID, 0, -14);

    build_nam_selector_bar(rack);
    build_nam_browser_modal(scr);

    apply_bypass_visual(1);
    update_nam_bar_state();
    lv_timer_create(ui_timer_cb, 33, nullptr);

    esp_lv_adapter_unlock();
}
