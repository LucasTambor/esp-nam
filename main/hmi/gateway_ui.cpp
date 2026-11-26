#include "hmi/gateway_ui.h"

#include "audio_task.h"
#include "board_audio.h"
#include "esp_lv_adapter.h"
#include "sdcard.h"

#include <cmath>
#include <cstdio>
#include <cstring>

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
static lv_obj_t *s_telemetry_label = nullptr;

static int s_last_bypass = -1;
static char s_last_sd_text[64] = "";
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

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);

    update_meter(&s_in_meter, stats.input_peak_db);
    update_meter(&s_out_meter, stats.output_peak_db);
    apply_bypass_visual(stats.bypass);

    s_tick_div++;
    if ((s_tick_div % 6u) == 1u) {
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
    lv_obj_set_size(header, 806, 56);
    lv_obj_set_scrollable(header, false);
    lv_obj_set_style_bg_opa(header, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_pad_all(header, 0, 0);

    /* SD status badge (top-left, clickable to re-probe) */
    s_sd_btn = lv_button_create(header);
    lv_obj_set_size(s_sd_btn, 236, 42);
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
    lv_obj_set_size(rate_pill, 196, 42);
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

    /* Main control well (hosts Bypass in M2; rotary knobs join in M4/M6) */
    lv_obj_t *well = lv_obj_create(rack);
    lv_obj_set_pos(well, 0, 74);
    lv_obj_set_size(well, 806, 456);
    lv_obj_set_scrollable(well, false);
    lv_obj_set_style_bg_color(well, lv_color_hex(0x11141A), 0);
    lv_obj_set_style_bg_opa(well, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(well, lv_color_hex(0x222834), 0);
    lv_obj_set_style_border_width(well, 1, 0);
    lv_obj_set_style_radius(well, 14, 0);

    s_bypass_btn = lv_button_create(well);
    lv_obj_set_size(s_bypass_btn, 340, 118);
    lv_obj_align(s_bypass_btn, LV_ALIGN_CENTER, 0, -24);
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

    s_telemetry_label = lv_label_create(well);
    lv_label_set_text(s_telemetry_label, "Blocks: 0   |   IO Errors: 0   |   Missed: 0   |   Gate: OPEN");
    lv_obj_set_style_text_font(s_telemetry_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_telemetry_label, lv_color_hex(0x7E899B), 0);
    lv_obj_align(s_telemetry_label, LV_ALIGN_BOTTOM_MID, 0, -18);

    apply_bypass_visual(1);
    lv_timer_create(ui_timer_cb, 33, nullptr);

    esp_lv_adapter_unlock();
}
