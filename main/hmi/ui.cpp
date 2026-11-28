#include "hmi/ui.h"

#include "audio_task.h"
#include "board_audio.h"
#include "dsp_settings.h"
#include "esp_heap_caps.h"
#include "esp_lv_adapter.h"
#include "esp_private/esp_clk.h"
#include "esp_timer.h"
#include "ir_store.h"
#include "model_store.h"
#include "sdcard.h"
#include "sdkconfig.h"
#include "usb_audio.h"

#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <strings.h>

static inline float eq_dial_to_db_local(float dial_0_10)
{
    const float clamped = dial_0_10 < 0.0f ? 0.0f : (dial_0_10 > 10.0f ? 10.0f : dial_0_10);
    return (clamped - 5.0f) * 2.4f;
}

static constexpr int kMeterSegments = 24;
static constexpr float kMeterMinDb = -60.0f;
static constexpr float kMeterMaxDb = 0.0f;
static constexpr int32_t kMeterSegW = 32;
static constexpr int32_t kMeterSegH = 15;
static constexpr int32_t kMeterSegPitch = 20;
static constexpr int32_t kMeterPadX = 6;
static constexpr int32_t kMeterPadY = 6;

struct MeterColumn {
    lv_obj_t *led_box;
    lv_obj_t *db_label;
    int lit;
    int last_lit;
    int last_db_tenths;
};

struct KnobWidget {
    lv_obj_t *cell;
    lv_obj_t *arc;
    lv_obj_t *cap;
    lv_obj_t *lbl_hit;
    lv_obj_t *val_label;
    int min_step;
    int max_step;
    int default_step;
    int step_tenths;
    bool is_dial;
    int last_tenths;
    uint32_t last_tap_ms;
    int32_t drag_start_y;
    int drag_start_step;
    bool cap_dragging;
    bool suppress_click;
    void (*apply_tenths)(int tenths);
};

static MeterColumn s_in_meter = {};
static MeterColumn s_out_meter = {};
static KnobWidget s_input_knob = {};
static KnobWidget s_thresh_knob = {};
static KnobWidget s_bass_knob = {};
static KnobWidget s_mid_knob = {};
static KnobWidget s_treble_knob = {};
static KnobWidget s_output_knob = {};
static lv_obj_t *s_gate_switch = nullptr;
static lv_obj_t *s_gate_state_lbl = nullptr;
static lv_obj_t *s_eq_switch = nullptr;
static lv_obj_t *s_eq_state_lbl = nullptr;
static lv_obj_t *s_bypass_btn = nullptr;
static lv_obj_t *s_bypass_title = nullptr;
static lv_obj_t *s_fps_lbl = nullptr;
static lv_obj_t *s_in_route_btn = nullptr;
static lv_obj_t *s_in_route_lbl = nullptr;
static lv_obj_t *s_out_route_btn = nullptr;
static lv_obj_t *s_out_route_lbl = nullptr;
static lv_obj_t *s_rate_lbl = nullptr;
static lv_obj_t *s_model_detail_label = nullptr;
static lv_obj_t *s_telemetry_label = nullptr;

/* NAM Model Selector Bar widgets */
static lv_obj_t *s_nam_field_btn = nullptr;
static lv_obj_t *s_nam_name_label = nullptr;
static lv_obj_t *s_nam_meta_btn = nullptr;
static lv_obj_t *s_nam_arch_label = nullptr;
static lv_obj_t *s_nam_loud_label = nullptr;

/* Cabinet IR Selector Bar widgets */
#ifdef CONFIG_ESP_NAM_CAB_IR
static lv_obj_t *s_ir_field_btn = nullptr;
static lv_obj_t *s_ir_name_label = nullptr;
static lv_obj_t *s_ir_meta_btn = nullptr;
static lv_obj_t *s_ir_top_label = nullptr;
static lv_obj_t *s_ir_sub_label = nullptr;
#endif

enum class BrowserMode : uint8_t {
    Nam = 0,
    Ir = 1,
};

using ModalFileRow = char[MODEL_STORE_NAME_MAX + 1];

/* Shared File Browser Modal widgets (.nam/.namb and .wav) */
static BrowserMode s_browser_mode = BrowserMode::Nam;
static lv_obj_t *s_modal_backdrop = nullptr;
static lv_obj_t *s_modal_hdr_label = nullptr;
static lv_obj_t *s_modal_list = nullptr;
static lv_obj_t *s_modal_count_label = nullptr;
static lv_obj_t *s_modal_empty_label = nullptr;
static lv_obj_t *s_modal_rows[MODEL_STORE_MAX_FILES] = {};
static lv_obj_t *s_modal_row_labels[MODEL_STORE_MAX_FILES] = {};
static ModalFileRow *s_modal_files = nullptr;
static int s_modal_file_count = 0;
static uint32_t s_modal_shown_gen = 0;
static bool s_modal_rescan_pending = false;

/* Settings / Telemetry Modal widgets */
static lv_obj_t *s_settings_backdrop = nullptr;
static lv_obj_t *s_settings_body_label = nullptr;
static lv_obj_t *s_usb_ch_btn = nullptr;
static lv_obj_t *s_usb_ch_lbl = nullptr;

static bool s_syncing_controls = false;
static int s_cached_gate_en = 1;
static float s_cached_gate_rel_ms = 120.0f;
static int s_cached_eq_en = 1;
static int s_last_bypass = -1;
static int s_last_gate_en = -1;
static int s_last_gate_state = -1;
static int s_last_eq_en = -1;
static int s_last_usb_ch = -1;
static char s_last_fps_text[32] = "";
static uint32_t s_render_frame_cnt = 0;
static int64_t s_fps_window_start_us = 0;
static uint32_t s_current_fps = 0;
static bool s_fps_valid = false;
static bool s_fps_self_redraw = false;
static char s_last_telemetry_text[192] = "";
static char s_last_in_route_text[32] = "";
static uint32_t s_last_in_route_border = 0;
static uint32_t s_last_in_route_bg = 0;
static char s_last_out_route_text[32] = "";
static uint32_t s_last_out_route_border = 0;
static uint32_t s_last_out_route_bg = 0;
static char s_last_rate_text[32] = "";
static char s_last_nam_text[192] = "";
static char s_last_detail_text[224] = "";
static char s_last_arch_text[32] = "";
static char s_last_loud_text[32] = "";
static uint32_t s_nam_border_hex = 0;
static uint32_t s_meta_border_hex = 0;
#ifdef CONFIG_ESP_NAM_CAB_IR
static char s_last_ir_text[192] = "";
static char s_last_ir_top_text[32] = "";
static char s_last_ir_sub_text[32] = "";
static uint32_t s_ir_border_hex = 0;
static uint32_t s_ir_meta_border_hex = 0;
#endif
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

static void on_meter_draw(lv_event_t *e)
{
    MeterColumn *m = static_cast<MeterColumn *>(lv_event_get_user_data(e));
    lv_obj_t *box_obj = lv_event_get_current_target_obj(e);
    lv_layer_t *layer = lv_event_get_layer(e);
    if (m == nullptr || box_obj == nullptr || layer == nullptr) {
        return;
    }

    lv_area_t box = {};
    lv_obj_get_coords(box_obj, &box);

    lv_draw_rect_dsc_t dsc;
    lv_draw_rect_dsc_init(&dsc);
    dsc.bg_opa = LV_OPA_COVER;
    dsc.radius = 3;
    dsc.border_width = 0;

    const lv_color_t off_c = lv_color_hex(0x1A222E);
    const int32_t x1 = box.x1 + kMeterPadX;
    const int32_t x2 = x1 + kMeterSegW - 1;

    /* top_i = 0 is segment 23 (0 dB); top_i = 23 is segment 0 (-60 dB). */
    for (int top_i = 0; top_i < kMeterSegments; ++top_i) {
        const int idx = (kMeterSegments - 1) - top_i;
        const int32_t y1 = box.y1 + kMeterPadY + top_i * kMeterSegPitch;
        const lv_area_t seg_area = {x1, y1, x2, y1 + kMeterSegH - 1};
        dsc.bg_color = (idx < m->lit) ? seg_on_color(idx) : off_c;
        lv_draw_rect(layer, &dsc, &seg_area);
    }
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
    lv_obj_set_clickable(led_box, false);
    lv_obj_set_style_bg_color(led_box, lv_color_hex(0x0D0F13), 0);
    lv_obj_set_style_bg_opa(led_box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(led_box, 0, 0);
    lv_obj_set_style_radius(led_box, 8, 0);
    lv_obj_set_style_pad_all(led_box, 0, 0);
    lv_obj_add_event_cb(led_box, on_meter_draw, LV_EVENT_DRAW_MAIN_END, out);

    lv_obj_t *db = lv_label_create(col);
    lv_label_set_text(db, "-inf");
    lv_obj_set_style_text_font(db, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(db, lv_color_hex(0x8A94A6), 0);
    out->led_box = led_box;
    out->db_label = db;
    out->lit = 0;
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

    if (lit != m->last_lit && m->led_box != nullptr) {
        const int prev = m->last_lit;
        m->lit = lit;
        m->last_lit = lit;
        if (prev < 0) {
            lv_obj_invalidate(m->led_box);
        } else {
            const int lo_idx = (lit < prev) ? lit : prev;
            const int hi_idx = ((lit > prev) ? lit : prev) - 1;
            if (hi_idx >= lo_idx) {
                lv_area_t box = {};
                lv_obj_get_coords(m->led_box, &box);
                const int top_first = (kMeterSegments - 1) - hi_idx;
                const int top_last = (kMeterSegments - 1) - lo_idx;
                const lv_area_t dirty = {
                    box.x1 + kMeterPadX,
                    box.y1 + kMeterPadY + top_first * kMeterSegPitch,
                    box.x1 + kMeterPadX + kMeterSegW - 1,
                    box.y1 + kMeterPadY + top_last * kMeterSegPitch + kMeterSegH - 1,
                };
                lv_obj_invalidate_area(m->led_box, &dirty);
            }
        }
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

static void format_knob_value(const KnobWidget *kw, int tenths)
{
    if (kw == nullptr || kw->val_label == nullptr) {
        return;
    }
    const float val = static_cast<float>(tenths) * 0.1f;
    char buf[24];
    if (kw->is_dial) {
        snprintf(buf, sizeof(buf), "%.1f", val);
    } else if (tenths > 0) {
        snprintf(buf, sizeof(buf), "+%.1f dB", val);
    } else {
        snprintf(buf, sizeof(buf), "%.1f dB", val);
    }
    lv_label_set_text(kw->val_label, buf);
}

static void sync_knob_from_value(KnobWidget *kw, float val)
{
    if (kw == nullptr || kw->arc == nullptr || kw->step_tenths <= 0) {
        return;
    }
    if (lv_obj_has_state(kw->arc, LV_STATE_PRESSED) || kw->cap_dragging) {
        return;
    }
    const int tenths = static_cast<int>(lroundf(val * 10.0f));
    if (tenths == kw->last_tenths) {
        return;
    }
    kw->last_tenths = tenths;
    s_syncing_controls = true;
    lv_arc_set_value(kw->arc, tenths / kw->step_tenths);
    s_syncing_controls = false;
    format_knob_value(kw, tenths);
}

static constexpr uint32_t kDoubleTapWindowMs = 450;

static void apply_input_tenths(int tenths)
{
    s_input_knob.last_tenths = tenths;
    format_knob_value(&s_input_knob, tenths);
    const float db = static_cast<float>(tenths) * 0.1f;
    audio_task_set_input_gain_db(db);
    dsp_settings_UpdateInputGain(db);
}

static void apply_thresh_tenths(int tenths)
{
    s_thresh_knob.last_tenths = tenths;
    format_knob_value(&s_thresh_knob, tenths);
    const float db = static_cast<float>(tenths) * 0.1f;
    audio_task_set_gate(s_cached_gate_en, db, s_cached_gate_rel_ms);
    dsp_settings_UpdateGate(s_cached_gate_en, db, s_cached_gate_rel_ms);
}

static void push_eq_from_knobs(void)
{
    const float bass = static_cast<float>(s_bass_knob.last_tenths) * 0.1f;
    const float mid = static_cast<float>(s_mid_knob.last_tenths) * 0.1f;
    const float treble = static_cast<float>(s_treble_knob.last_tenths) * 0.1f;
    audio_task_set_eq(s_cached_eq_en, bass, mid, treble);
    dsp_settings_UpdateEq(s_cached_eq_en, bass, mid, treble);
}

static void apply_bass_tenths(int tenths)
{
    s_bass_knob.last_tenths = tenths;
    format_knob_value(&s_bass_knob, tenths);
    push_eq_from_knobs();
}

static void apply_mid_tenths(int tenths)
{
    s_mid_knob.last_tenths = tenths;
    format_knob_value(&s_mid_knob, tenths);
    push_eq_from_knobs();
}

static void apply_treble_tenths(int tenths)
{
    s_treble_knob.last_tenths = tenths;
    format_knob_value(&s_treble_knob, tenths);
    push_eq_from_knobs();
}

static void apply_output_tenths(int tenths)
{
    s_output_knob.last_tenths = tenths;
    format_knob_value(&s_output_knob, tenths);
    const float db = static_cast<float>(tenths) * 0.1f;
    audio_task_set_output_trim_db(db);
    dsp_settings_UpdateOutputTrim(db);
}

static void reset_knob_to_default(KnobWidget *kw)
{
    if (kw == nullptr || kw->arc == nullptr || kw->apply_tenths == nullptr) {
        return;
    }
    s_syncing_controls = true;
    lv_arc_set_value(kw->arc, kw->default_step);
    s_syncing_controls = false;
    kw->apply_tenths(kw->default_step * kw->step_tenths);
}

static void on_knob_arc_changed(lv_event_t *e)
{
    if (s_syncing_controls) {
        return;
    }
    KnobWidget *kw = static_cast<KnobWidget *>(lv_event_get_user_data(e));
    if (kw == nullptr || kw->apply_tenths == nullptr) {
        return;
    }
    lv_obj_t *arc = lv_event_get_target_obj(e);
    kw->apply_tenths(static_cast<int>(lv_arc_get_value(arc)) * kw->step_tenths);
}

static void on_knob_arc_double_clicked(lv_event_t *e)
{
    KnobWidget *kw = static_cast<KnobWidget *>(lv_event_get_user_data(e));
    reset_knob_to_default(kw);
}

static void on_knob_tap_target_clicked(lv_event_t *e)
{
    KnobWidget *kw = static_cast<KnobWidget *>(lv_event_get_user_data(e));
    if (kw == nullptr) {
        return;
    }
    const uint32_t now = lv_tick_get();
    if (kw->last_tap_ms != 0 && lv_tick_elaps(kw->last_tap_ms) <= kDoubleTapWindowMs) {
        kw->last_tap_ms = 0;
        reset_knob_to_default(kw);
    } else {
        kw->last_tap_ms = (now == 0) ? 1u : now;
    }
}

static void on_knob_cap_pressed(lv_event_t *e)
{
    KnobWidget *kw = static_cast<KnobWidget *>(lv_event_get_user_data(e));
    if (kw == nullptr || kw->arc == nullptr) {
        return;
    }
    lv_indev_t *indev = lv_indev_active();
    if (indev == nullptr) {
        return;
    }
    lv_point_t pt = {};
    lv_indev_get_point(indev, &pt);
    kw->drag_start_y = pt.y;
    kw->drag_start_step = static_cast<int>(lv_arc_get_value(kw->arc));
    kw->cap_dragging = false;
    kw->suppress_click = false;
}

static void on_knob_cap_pressing(lv_event_t *e)
{
    KnobWidget *kw = static_cast<KnobWidget *>(lv_event_get_user_data(e));
    if (kw == nullptr || kw->arc == nullptr || kw->apply_tenths == nullptr) {
        return;
    }
    lv_indev_t *indev = lv_indev_active();
    if (indev == nullptr) {
        return;
    }
    lv_point_t pt = {};
    lv_indev_get_point(indev, &pt);
    const int32_t dy = kw->drag_start_y - pt.y; /* Upward drag turns knob clockwise */
    if (!kw->cap_dragging && std::abs(dy) >= 4) {
        kw->cap_dragging = true;
        kw->suppress_click = true;
        kw->last_tap_ms = 0;
    }
    if (!kw->cap_dragging) {
        return;
    }

    constexpr int32_t kFullSweepPx = 150;
    const int32_t span = kw->max_step - kw->min_step;
    const int32_t numer = dy * span + ((dy >= 0) ? (kFullSweepPx / 2) : -(kFullSweepPx / 2));
    int next_step = kw->drag_start_step + static_cast<int>(numer / kFullSweepPx);
    if (next_step < kw->min_step) {
        next_step = kw->min_step;
    } else if (next_step > kw->max_step) {
        next_step = kw->max_step;
    }

    if (next_step != static_cast<int>(lv_arc_get_value(kw->arc))) {
        s_syncing_controls = true;
        lv_arc_set_value(kw->arc, next_step);
        s_syncing_controls = false;
        kw->apply_tenths(next_step * kw->step_tenths);
    }
}

static void on_knob_cap_released(lv_event_t *e)
{
    KnobWidget *kw = static_cast<KnobWidget *>(lv_event_get_user_data(e));
    if (kw != nullptr) {
        kw->cap_dragging = false;
    }
}

static void on_knob_cap_clicked(lv_event_t *e)
{
    KnobWidget *kw = static_cast<KnobWidget *>(lv_event_get_user_data(e));
    if (kw == nullptr) {
        return;
    }
    if (kw->suppress_click) {
        kw->suppress_click = false;
        return;
    }
    on_knob_tap_target_clicked(e);
}

static void on_gate_switch_changed(lv_event_t *e)
{
    if (s_syncing_controls) {
        return;
    }
    lv_obj_t *sw = lv_event_get_target_obj(e);
    const int enabled = lv_obj_has_state(sw, LV_STATE_CHECKED) ? 1 : 0;
    s_last_gate_en = enabled;
    s_cached_gate_en = enabled;

    const float thr_db = static_cast<float>(s_thresh_knob.last_tenths) * 0.1f;
    audio_task_set_gate(enabled, thr_db, s_cached_gate_rel_ms);
    dsp_settings_UpdateGate(enabled, thr_db, s_cached_gate_rel_ms);
}

static void update_eq_state_badge(int enabled)
{
    if (s_eq_state_lbl == nullptr) {
        return;
    }
    if (enabled != 0) {
        lv_label_set_text(s_eq_state_lbl, "ON");
        lv_obj_set_style_text_color(s_eq_state_lbl, lv_color_hex(0x48D597), 0);
    } else {
        lv_label_set_text(s_eq_state_lbl, "OFF");
        lv_obj_set_style_text_color(s_eq_state_lbl, lv_color_hex(0x6E7C94), 0);
    }
}

static void on_eq_switch_changed(lv_event_t *e)
{
    if (s_syncing_controls) {
        return;
    }
    lv_obj_t *sw = lv_event_get_target_obj(e);
    const int enabled = lv_obj_has_state(sw, LV_STATE_CHECKED) ? 1 : 0;
    s_last_eq_en = enabled;
    s_cached_eq_en = enabled;
    update_eq_state_badge(enabled);
    push_eq_from_knobs();
}

static void build_rotary_knob(lv_obj_t *parent, int x_offset, const char *name, int min_step, int max_step,
                              int default_step, int init_step, int step_tenths, bool is_dial,
                              void (*apply_fn)(int tenths), KnobWidget *out)
{
    lv_obj_t *cell = lv_obj_create(parent);
    lv_obj_set_size(cell, 128, 162);
    lv_obj_align(cell, LV_ALIGN_TOP_MID, x_offset, 2);
    lv_obj_set_scrollable(cell, false);
    lv_obj_set_style_bg_opa(cell, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(cell, 0, 0);
    lv_obj_set_style_pad_all(cell, 0, 0);

    lv_obj_t *arc = lv_arc_create(cell);
    lv_obj_set_size(arc, 98, 98);
    lv_obj_align(arc, LV_ALIGN_TOP_MID, 0, 2);
    lv_arc_set_rotation(arc, 135);
    lv_arc_set_bg_angles(arc, 0, 270);
    lv_arc_set_range(arc, min_step, max_step);
    lv_arc_set_change_rate(arc, 3600);
    lv_arc_set_value(arc, init_step);
    lv_obj_set_ext_click_area(arc, 10);

    /* Outer dark track + glowing blue halo indicator */
    lv_obj_set_style_arc_width(arc, 7, LV_PART_MAIN);
    lv_obj_set_style_arc_color(arc, lv_color_hex(0x1E2533), LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(arc, true, LV_PART_MAIN);

    lv_obj_set_style_arc_width(arc, 7, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(arc, lv_color_hex(0x2EA8FF), LV_PART_INDICATOR);
    lv_obj_set_style_arc_rounded(arc, true, LV_PART_INDICATOR);

    lv_obj_set_style_bg_color(arc, lv_color_hex(0x74D2FF), LV_PART_KNOB);
    lv_obj_set_style_pad_all(arc, 2, LV_PART_KNOB);
    lv_obj_add_event_cb(arc, on_knob_arc_changed, LV_EVENT_VALUE_CHANGED, out);
    lv_obj_add_event_cb(arc, on_knob_arc_double_clicked, LV_EVENT_DOUBLE_CLICKED, out);

    /* Matte-black rotary cap inside the halo (vertical drag adjusts knob; double-tap resets to default) */
    lv_obj_t *cap = lv_obj_create(cell);
    lv_obj_set_size(cap, 68, 68);
    lv_obj_align(cap, LV_ALIGN_TOP_MID, 0, 17);
    lv_obj_set_scrollable(cap, false);
    lv_obj_set_clickable(cap, true);
    lv_obj_set_style_bg_color(cap, lv_color_hex(0x181C24), 0);
    lv_obj_set_style_bg_color(cap, lv_color_hex(0x222936), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(cap, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(cap, lv_color_hex(0x2D3646), 0);
    lv_obj_set_style_border_width(cap, 2, 0);
    lv_obj_set_style_radius(cap, LV_RADIUS_CIRCLE, 0);
    lv_obj_add_event_cb(cap, on_knob_cap_pressed, LV_EVENT_PRESSED, out);
    lv_obj_add_event_cb(cap, on_knob_cap_pressing, LV_EVENT_PRESSING, out);
    lv_obj_add_event_cb(cap, on_knob_cap_released, LV_EVENT_RELEASED, out);
    lv_obj_add_event_cb(cap, on_knob_cap_released, LV_EVENT_PRESS_LOST, out);
    lv_obj_add_event_cb(cap, on_knob_cap_clicked, LV_EVENT_CLICKED, out);

    /* Label hit zone so double-tapping the title or readout also resets to default */
    lv_obj_t *lbl_hit = lv_obj_create(cell);
    lv_obj_set_size(lbl_hit, 124, 50);
    lv_obj_align(lbl_hit, LV_ALIGN_TOP_MID, 0, 106);
    lv_obj_set_scrollable(lbl_hit, false);
    lv_obj_set_clickable(lbl_hit, true);
    lv_obj_set_style_bg_opa(lbl_hit, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(lbl_hit, 0, 0);
    lv_obj_set_style_pad_all(lbl_hit, 0, 0);
    lv_obj_add_event_cb(lbl_hit, on_knob_tap_target_clicked, LV_EVENT_CLICKED, out);

    lv_obj_t *title = lv_label_create(cell);
    lv_label_set_text(title, name);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0xD8E2F0), 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 108);

    lv_obj_t *val = lv_label_create(cell);
    lv_obj_set_style_text_font(val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(val, lv_color_hex(0x5CC8FF), 0);
    lv_obj_align(val, LV_ALIGN_TOP_MID, 0, 132);

    out->cell = cell;
    out->arc = arc;
    out->cap = cap;
    out->lbl_hit = lbl_hit;
    out->val_label = val;
    out->min_step = min_step;
    out->max_step = max_step;
    out->default_step = default_step;
    out->step_tenths = step_tenths;
    out->is_dial = is_dial;
    out->last_tenths = init_step * step_tenths;
    out->last_tap_ms = 0;
    out->drag_start_y = 0;
    out->drag_start_step = init_step;
    out->cap_dragging = false;
    out->suppress_click = false;
    out->apply_tenths = apply_fn;
    format_knob_value(out, out->last_tenths);
}

[[maybe_unused]] static void disable_knob_widget(KnobWidget *kw)
{
    if (kw == nullptr || kw->cell == nullptr) {
        return;
    }
    lv_obj_set_style_opa(kw->cell, LV_OPA_40, 0);
    if (kw->arc != nullptr) {
        lv_obj_add_state(kw->arc, LV_STATE_DISABLED);
        lv_obj_set_clickable(kw->arc, false);
    }
    if (kw->cap != nullptr) {
        lv_obj_set_clickable(kw->cap, false);
    }
    if (kw->lbl_hit != nullptr) {
        lv_obj_set_clickable(kw->lbl_hit, false);
    }
    if (kw->val_label != nullptr) {
        lv_label_set_text(kw->val_label, "N/A");
    }
}

static void apply_bypass_visual(int bypass)
{
    if (bypass == s_last_bypass || s_bypass_btn == nullptr) {
        return;
    }
    s_last_bypass = bypass;
    if (bypass != 0) {
        lv_obj_set_style_bg_color(s_bypass_btn, lv_color_hex(0x232936), 0);
        lv_obj_set_style_border_color(s_bypass_btn, lv_color_hex(0x6E7C94), 0);
        lv_label_set_text(s_bypass_title, "BYPASS: ON (DRY)");
    } else {
        lv_obj_set_style_bg_color(s_bypass_btn, lv_color_hex(0x163452), 0);
        lv_obj_set_style_border_color(s_bypass_btn, lv_color_hex(0x2EA8FF), 0);
        lv_label_set_text(s_bypass_title, "ACTIVE CHAIN");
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

static void on_disp_render_ready(lv_event_t *e)
{
    (void)e;
    s_render_frame_cnt++;
}

static void sync_fps_label(const audio_task_stats &stats, bool from_fps_window)
{
    if (s_fps_lbl == nullptr) {
        return;
    }
    char fps_txt[32];
    if (s_fps_valid) {
        snprintf(fps_txt, sizeof(fps_txt), "%" PRIu32 " fps | %d%% | %d%%",
                 s_current_fps, stats.cpu0_busy_pct, stats.cpu1_busy_pct);
    } else {
        snprintf(fps_txt, sizeof(fps_txt), "-- fps | %d%% | %d%%",
                 stats.cpu0_busy_pct, stats.cpu1_busy_pct);
    }
    if (strcmp(fps_txt, s_last_fps_text) != 0) {
        snprintf(s_last_fps_text, sizeof(s_last_fps_text), "%s", fps_txt);
        lv_label_set_text(s_fps_lbl, fps_txt);
        s_fps_self_redraw = from_fps_window;
    }
}

static void sample_fps_window(const audio_task_stats &stats, bool modal_open)
{
    const int64_t now_us = esp_timer_get_time();
    if (s_fps_window_start_us == 0) {
        s_fps_window_start_us = now_us;
        s_render_frame_cnt = 0;
        return;
    }
    const int64_t elapsed_us = now_us - s_fps_window_start_us;
    if (elapsed_us < 1000000LL) {
        return;
    }

    uint32_t frames = s_render_frame_cnt;
    s_render_frame_cnt = 0;
    s_fps_window_start_us = now_us;

    if (frames == 1u && s_fps_self_redraw) {
        frames = 0u;
    }
    s_fps_self_redraw = false;

    s_current_fps = static_cast<uint32_t>(
        (static_cast<int64_t>(frames) * 1000000LL + (elapsed_us / 2)) / elapsed_us);
    s_fps_valid = true;

    if (!modal_open) {
        sync_fps_label(stats, true);
    }
}

static double compute_active_latency_ms(const audio_task_stats &stats, const uac_audio_status_t &uac)
{
    const double block_ms = (1000.0 * BOARD_AUDIO_BLOCK_FRAMES) / BOARD_AUDIO_SAMPLE_RATE_HZ;
    const bool in_i2s = stats.i2s_available != 0 && stats.in_route_active == AUDIO_ROUTE_I2S;
    const bool out_i2s = stats.i2s_available != 0 && stats.out_route_active == AUDIO_ROUTE_I2S;
    const bool using_i2s = in_i2s || out_i2s;
    constexpr double kHalfCodecDelayMs = 0.30;
    constexpr double kUsbUrbMs = 2.00;
    const double in_lat_ms = in_i2s ? (block_ms + kHalfCodecDelayMs)
                                    : (kUsbUrbMs + (1000.0 * uac.rx.ring_fill_frames) / BOARD_AUDIO_SAMPLE_RATE_HZ);
    const double out_lat_ms = out_i2s ? (block_ms + kHalfCodecDelayMs)
                                      : ((1000.0 * uac.tx.ring_fill_frames) / BOARD_AUDIO_SAMPLE_RATE_HZ +
                                         3.0 * kUsbUrbMs);
    return in_lat_ms + out_lat_ms + (using_i2s ? 0.0 : block_ms);
}

static void update_route_pills(const audio_task_stats &stats, const uac_audio_status_t &uac)
{
#if !defined(CONFIG_ESP_NAM_CODEC) && !defined(CONFIG_ESP_NAM_USB_AUDIO)
    (void)uac;
    if (s_in_route_btn != nullptr && s_in_route_lbl != nullptr && strcmp("IN: TMR", s_last_in_route_text) != 0) {
        snprintf(s_last_in_route_text, sizeof(s_last_in_route_text), "IN: TMR");
        lv_label_set_text(s_in_route_lbl, "IN: TMR");
    }
    if (s_out_route_btn != nullptr && s_out_route_lbl != nullptr && strcmp("OUT: TMR", s_last_out_route_text) != 0) {
        snprintf(s_last_out_route_text, sizeof(s_last_out_route_text), "OUT: TMR");
        lv_label_set_text(s_out_route_lbl, "OUT: TMR");
    }
    if (s_rate_lbl != nullptr && strcmp("48k | 1.33 ms", s_last_rate_text) != 0) {
        snprintf(s_last_rate_text, sizeof(s_last_rate_text), "48k | 1.33 ms");
        lv_label_set_text(s_rate_lbl, "48k | 1.33 ms");
    }
    (void)stats;
    return;
#else
    if (s_in_route_btn != nullptr && s_in_route_lbl != nullptr) {
        char in_txt[32];
        uint32_t in_border = 0x2EA8FF;
        uint32_t in_bg = 0x101318;
        uint32_t in_fg = 0xD8E2F0;
        if (stats.in_route_active == AUDIO_ROUTE_I2S) {
            if (stats.i2s_available != 0) {
                snprintf(in_txt, sizeof(in_txt), "IN: I2S");
            } else {
                snprintf(in_txt, sizeof(in_txt), "IN: I2S --");
                in_border = 0xE6A23C;
                in_bg = 0x241D14;
                in_fg = 0xFFD280;
            }
        } else if (uac.rx.streaming) {
            if (uac.rx.channels >= 2) {
                snprintf(in_txt, sizeof(in_txt), "IN: USB C%d", stats.usb_in_ch);
            } else {
                snprintf(in_txt, sizeof(in_txt), "IN: USB");
            }
            in_border = 0x48D597;
            in_bg = 0x122620;
            in_fg = 0xF2F6FA;
        } else {
            snprintf(in_txt, sizeof(in_txt), "IN: USB --");
            in_border = 0xE6A23C;
            in_bg = 0x241D14;
            in_fg = 0xFFD280;
        }
        if (strcmp(in_txt, s_last_in_route_text) != 0) {
            snprintf(s_last_in_route_text, sizeof(s_last_in_route_text), "%s", in_txt);
            lv_label_set_text(s_in_route_lbl, in_txt);
            lv_obj_set_style_text_color(s_in_route_lbl, lv_color_hex(in_fg), 0);
        }
        if (in_border != s_last_in_route_border) {
            s_last_in_route_border = in_border;
            lv_obj_set_style_border_color(s_in_route_btn, lv_color_hex(in_border), 0);
        }
        if (in_bg != s_last_in_route_bg) {
            s_last_in_route_bg = in_bg;
            lv_obj_set_style_bg_color(s_in_route_btn, lv_color_hex(in_bg), 0);
        }
    }

    if (s_out_route_btn != nullptr && s_out_route_lbl != nullptr) {
        char out_txt[32];
        uint32_t out_border = 0x2EA8FF;
        uint32_t out_bg = 0x101318;
        uint32_t out_fg = 0xD8E2F0;
        if (stats.out_route_active == AUDIO_ROUTE_I2S) {
            if (stats.i2s_available != 0) {
                snprintf(out_txt, sizeof(out_txt), "OUT: I2S");
            } else {
                snprintf(out_txt, sizeof(out_txt), "OUT: I2S --");
                out_border = 0xE6A23C;
                out_bg = 0x241D14;
                out_fg = 0xFFD280;
            }
        } else if (uac.tx.streaming) {
            snprintf(out_txt, sizeof(out_txt), "OUT: USB");
            out_border = 0x48D597;
            out_bg = 0x122620;
            out_fg = 0xF2F6FA;
        } else {
            snprintf(out_txt, sizeof(out_txt), "OUT: USB --");
            out_border = 0xE6A23C;
            out_bg = 0x241D14;
            out_fg = 0xFFD280;
        }
        if (strcmp(out_txt, s_last_out_route_text) != 0) {
            snprintf(s_last_out_route_text, sizeof(s_last_out_route_text), "%s", out_txt);
            lv_label_set_text(s_out_route_lbl, out_txt);
            lv_obj_set_style_text_color(s_out_route_lbl, lv_color_hex(out_fg), 0);
        }
        if (out_border != s_last_out_route_border) {
            s_last_out_route_border = out_border;
            lv_obj_set_style_border_color(s_out_route_btn, lv_color_hex(out_border), 0);
        }
        if (out_bg != s_last_out_route_bg) {
            s_last_out_route_bg = out_bg;
            lv_obj_set_style_bg_color(s_out_route_btn, lv_color_hex(out_bg), 0);
        }
    }

    if (s_rate_lbl != nullptr) {
        char rate_txt[32];
        const bool in_ready = (stats.in_route_active == AUDIO_ROUTE_I2S && stats.i2s_available != 0) || uac.rx.streaming;
        const bool out_ready =
            (stats.out_route_active == AUDIO_ROUTE_I2S && stats.i2s_available != 0) || uac.tx.streaming;
        if (!in_ready || !out_ready) {
            snprintf(rate_txt, sizeof(rate_txt), "48k | %s --",
                     (stats.in_route_active == AUDIO_ROUTE_USB || stats.out_route_active == AUDIO_ROUTE_USB) ? "USB"
                                                                                                             : "I2S");
        } else if (stats.in_route_active == AUDIO_ROUTE_I2S && stats.out_route_active == AUDIO_ROUTE_I2S) {
            snprintf(rate_txt, sizeof(rate_txt), "48k | 3.27 ms");
        } else {
            snprintf(rate_txt, sizeof(rate_txt), "48k | %.1f ms", compute_active_latency_ms(stats, uac));
        }
        if (strcmp(rate_txt, s_last_rate_text) != 0) {
            snprintf(s_last_rate_text, sizeof(s_last_rate_text), "%s", rate_txt);
            lv_label_set_text(s_rate_lbl, rate_txt);
        }
    }

    if (s_usb_ch_lbl != nullptr && stats.usb_in_ch != s_last_usb_ch) {
        s_last_usb_ch = stats.usb_in_ch;
        lv_label_set_text_fmt(s_usb_ch_lbl, "USB In: Ch %d", stats.usb_in_ch);
    }
#endif
}

#if defined(CONFIG_ESP_NAM_CODEC) && defined(CONFIG_ESP_NAM_USB_AUDIO)
static void on_in_route_clicked(lv_event_t *e)
{
    (void)e;
    audio_task_stats st = {};
    audio_task_copy_stats(&st);
    if (st.i2s_available == 0) {
        return;
    }
    const int next = (st.in_route_active == AUDIO_ROUTE_USB) ? AUDIO_ROUTE_I2S : AUDIO_ROUTE_USB;
    audio_task_set_input_route(next);
    dsp_settings_UpdateRoutes(next, st.out_route_pref);
    audio_task_copy_stats(&st);
    uac_audio_status_t uac = {};
    usb_audio_get_status(&uac);
    update_route_pills(st, uac);
}

static void on_out_route_clicked(lv_event_t *e)
{
    (void)e;
    audio_task_stats st = {};
    audio_task_copy_stats(&st);
    if (st.i2s_available == 0) {
        return;
    }
    const int next = (st.out_route_active == AUDIO_ROUTE_USB) ? AUDIO_ROUTE_I2S : AUDIO_ROUTE_USB;
    audio_task_set_output_route(next);
    dsp_settings_UpdateRoutes(st.in_route_pref, next);
    audio_task_copy_stats(&st);
    uac_audio_status_t uac = {};
    usb_audio_get_status(&uac);
    update_route_pills(st, uac);
}
#endif

static void on_usb_ch_clicked(lv_event_t *e)
{
    (void)e;
    audio_task_stats st = {};
    audio_task_copy_stats(&st);
    const int next_ch = (st.usb_in_ch == 2) ? 1 : 2;
    audio_task_set_usb_input_channel(next_ch);
    dsp_settings_UpdateUsbChannel(next_ch);
    audio_task_copy_stats(&st);
    uac_audio_status_t uac = {};
    usb_audio_get_status(&uac);
    update_route_pills(st, uac);
}

static void on_slim_pill_clicked(lv_event_t *e)
{
    (void)e;
    model_store_info_t info = {};
    model_store_get_info(&info);
    if (!info.loaded || !info.is_slimmable) {
        return;
    }
    const float next = info.slim_value < 0.5f ? 1.0f : 0.0f;
    dsp_settings_UpdateSlim(next);
    (void)model_store_request_slim(next);
}

#ifdef CONFIG_ESP_NAM_CAB_IR
static void on_ir_meta_clicked(lv_event_t *e)
{
    (void)e;
    ir_store_info_t info = {};
    ir_store_get_info(&info);
    if (!info.loaded) {
        return;
    }
    audio_task_stats st = {};
    audio_task_copy_stats(&st);
    const int next = st.ir_enabled ? 0 : 1;
    audio_task_set_ir_enabled(next);
    dsp_settings_UpdateIrEnabled(next);
}
#endif

static void close_browser_modal(void)
{
    if (s_modal_backdrop != nullptr) {
        lv_obj_set_hidden(s_modal_backdrop, true);
        s_tick_div = 0;
    }
}

static void on_modal_item_clicked(lv_event_t *e)
{
    const intptr_t idx = reinterpret_cast<intptr_t>(lv_event_get_user_data(e));
    if (s_modal_files != nullptr && idx >= 0 && idx < s_modal_file_count) {
        if (s_browser_mode == BrowserMode::Nam) {
            (void)model_store_request_load(s_modal_files[idx]);
        } else {
            audio_task_set_ir_enabled(1);
            dsp_settings_UpdateIrEnabled(1);
            (void)ir_store_request_load(s_modal_files[idx]);
        }
    }
    close_browser_modal();
}

static void ensure_modal_row_slot(int idx)
{
    if (idx < 0 || idx >= MODEL_STORE_MAX_FILES || s_modal_list == nullptr || s_modal_rows[idx] != nullptr) {
        return;
    }

    lv_obj_t *row = lv_button_create(s_modal_list);
    lv_obj_set_size(row, 668, 50);
    lv_obj_set_style_bg_color(row, lv_color_hex(0x10141C), 0);
    lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(row, lv_color_hex(0x252D3C), 0);
    lv_obj_set_style_border_width(row, 1, 0);
    lv_obj_set_style_radius(row, 10, 0);
    lv_obj_set_style_shadow_width(row, 0, 0);
    lv_obj_set_style_pad_hor(row, 14, 0);
    lv_obj_add_event_cb(row, on_modal_item_clicked, LV_EVENT_CLICKED,
                        reinterpret_cast<void *>(static_cast<intptr_t>(idx)));

    lv_obj_t *lbl = lv_label_create(row);
    lv_obj_set_width(lbl, 636);
    lv_label_set_long_mode(lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(lbl, lv_color_hex(0xD8E2F0), 0);
    lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 0, 0);

    s_modal_rows[idx] = row;
    s_modal_row_labels[idx] = lbl;
}

static void hide_all_modal_rows_from(int start_idx)
{
    for (int i = start_idx; i < MODEL_STORE_MAX_FILES; ++i) {
        if (s_modal_rows[i] != nullptr) {
            lv_obj_set_hidden(s_modal_rows[i], true);
        }
    }
}

static void populate_browser_modal(void)
{
    if (s_modal_list == nullptr) {
        return;
    }
    if (s_modal_files == nullptr) {
        void *p = heap_caps_calloc(MODEL_STORE_MAX_FILES, sizeof(ModalFileRow), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (p == nullptr) {
            p = heap_caps_calloc(MODEL_STORE_MAX_FILES, sizeof(ModalFileRow), MALLOC_CAP_8BIT);
        }
        s_modal_files = static_cast<ModalFileRow *>(p);
        if (s_modal_files == nullptr) {
            return;
        }
    }

    const bool is_nam = (s_browser_mode == BrowserMode::Nam);
    if (s_modal_hdr_label != nullptr) {
        lv_label_set_text(s_modal_hdr_label, is_nam ? LV_SYMBOL_DIRECTORY "  Select NAM Model (/sdcard)"
                                                    : LV_SYMBOL_DIRECTORY "  Select Cabinet IR (/sdcard/*.wav)");
    }

    static_assert(MODEL_STORE_NAME_MAX == IR_STORE_NAME_MAX, "Filename max mismatch");
    static_assert(MODEL_STORE_MAX_FILES == IR_STORE_MAX_FILES, "Max files mismatch");

    uint32_t cat_gen = 0;
    s_modal_file_count = is_nam ? model_store_get_cached_files(s_modal_files, MODEL_STORE_MAX_FILES, &cat_gen)
                                : ir_store_get_cached_files(s_modal_files, IR_STORE_MAX_FILES, &cat_gen);
    s_modal_shown_gen = cat_gen;

    if (s_modal_empty_label == nullptr) {
        s_modal_empty_label = lv_label_create(s_modal_list);
        lv_obj_set_style_text_font(s_modal_empty_label, &lv_font_montserrat_16, 0);
    }

    if (s_modal_file_count == -2) {
        hide_all_modal_rows_from(0);
        s_modal_rescan_pending = true;
        sdcard_request_refresh();
        lv_label_set_text(s_modal_count_label, "Scanning...");
        lv_label_set_text(s_modal_empty_label, "Scanning /sdcard directory...");
        lv_obj_set_style_text_color(s_modal_empty_label, lv_color_hex(0x8CCBFF), 0);
        lv_obj_set_hidden(s_modal_empty_label, false);
        return;
    }

    if (s_modal_file_count < 0) {
        hide_all_modal_rows_from(0);
        lv_label_set_text(s_modal_count_label, s_modal_rescan_pending ? "Scanning..." : "SD absent");
        lv_label_set_text(s_modal_empty_label, "MicroSD card not detected. Insert FAT32 card and tap Rescan.");
        lv_obj_set_style_text_color(s_modal_empty_label, lv_color_hex(0xFF7A7A), 0);
        lv_obj_set_hidden(s_modal_empty_label, false);
        return;
    }

    char cnt_buf[32];
    if (s_modal_rescan_pending) {
        snprintf(cnt_buf, sizeof(cnt_buf), "Scanning...");
    } else {
        snprintf(cnt_buf, sizeof(cnt_buf), "%d file%s", s_modal_file_count, s_modal_file_count == 1 ? "" : "s");
    }
    lv_label_set_text(s_modal_count_label, cnt_buf);

    if (s_modal_file_count == 0) {
        hide_all_modal_rows_from(0);
        lv_label_set_text(s_modal_empty_label, is_nam ? "No .nam or .namb files found in /sdcard root."
                                                      : "No .wav Cabinet IR files found in /sdcard root.");
        lv_obj_set_style_text_color(s_modal_empty_label, lv_color_hex(0x8A94A6), 0);
        lv_obj_set_hidden(s_modal_empty_label, false);
        return;
    }

    lv_obj_set_hidden(s_modal_empty_label, true);

    char active_name[MODEL_STORE_NAME_MAX + 1] = "";
    bool has_active = false;
    if (is_nam) {
        model_store_info_t cur = {};
        model_store_get_info(&cur);
        has_active = cur.loaded;
        snprintf(active_name, sizeof(active_name), "%s", cur.name);
    } else {
        ir_store_info_t cur = {};
        ir_store_get_info(&cur);
        has_active = cur.loaded;
        snprintf(active_name, sizeof(active_name), "%s", cur.name);
    }

    lv_obj_t *active_row = nullptr;
    for (int i = 0; i < s_modal_file_count; ++i) {
        ensure_modal_row_slot(i);
        lv_obj_t *row = s_modal_rows[i];
        lv_obj_t *lbl = s_modal_row_labels[i];
        if (row == nullptr || lbl == nullptr) {
            continue;
        }

        const bool active = has_active && (strcasecmp(active_name, s_modal_files[i]) == 0);
        lv_obj_set_style_bg_color(row, active ? lv_color_hex(0x163452) : lv_color_hex(0x10141C), 0);
        lv_obj_set_style_border_color(row, active ? lv_color_hex(0x2EA8FF) : lv_color_hex(0x252D3C), 0);
        lv_label_set_text_fmt(lbl, "%s  %s", active ? LV_SYMBOL_OK : (is_nam ? LV_SYMBOL_AUDIO : LV_SYMBOL_VOLUME_MAX),
                              s_modal_files[i]);
        lv_obj_set_style_text_color(lbl, active ? lv_color_hex(0xFFFFFF) : lv_color_hex(0xD8E2F0), 0);
        lv_obj_set_hidden(row, false);
        if (active) {
            active_row = row;
        }
    }
    hide_all_modal_rows_from(s_modal_file_count);

    lv_obj_update_layout(s_modal_list);
    if (active_row != nullptr) {
        lv_obj_scroll_to_view(active_row, LV_ANIM_OFF);
    } else {
        lv_obj_scroll_to_y(s_modal_list, 0, LV_ANIM_OFF);
    }
}

static void on_nam_browse_clicked(lv_event_t *e)
{
    (void)e;
    if (s_modal_backdrop == nullptr) {
        return;
    }
    s_browser_mode = BrowserMode::Nam;
    s_modal_rescan_pending = false;
    populate_browser_modal();
    lv_obj_set_hidden(s_modal_backdrop, false);
}

#ifdef CONFIG_ESP_NAM_CAB_IR
static void on_ir_browse_clicked(lv_event_t *e)
{
    (void)e;
    if (s_modal_backdrop == nullptr) {
        return;
    }
    s_browser_mode = BrowserMode::Ir;
    s_modal_rescan_pending = false;
    populate_browser_modal();
    lv_obj_set_hidden(s_modal_backdrop, false);
}
#endif

static void on_modal_rescan_clicked(lv_event_t *e)
{
    (void)e;
    s_modal_rescan_pending = true;
    if (s_modal_count_label != nullptr) {
        lv_label_set_text(s_modal_count_label, "Scanning...");
    }
    sdcard_request_refresh();
}

static void on_modal_close_clicked(lv_event_t *e)
{
    (void)e;
    close_browser_modal();
}

static void on_modal_backdrop_clicked(lv_event_t *e)
{
    if (lv_event_get_target_obj(e) == s_modal_backdrop) {
        close_browser_modal();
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

#ifdef CONFIG_ESP_NAM_CAB_IR
static void on_ir_prev_clicked(lv_event_t *e)
{
    (void)e;
    audio_task_set_ir_enabled(1);
    dsp_settings_UpdateIrEnabled(1);
    (void)ir_store_request_step(-1);
}

static void on_ir_next_clicked(lv_event_t *e)
{
    (void)e;
    audio_task_set_ir_enabled(1);
    dsp_settings_UpdateIrEnabled(1);
    (void)ir_store_request_step(1);
}

static void on_ir_clear_clicked(lv_event_t *e)
{
    (void)e;
    (void)ir_store_request_load("none");
}
#endif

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

static void update_nam_bar_state(const audio_task_stats &stats)
{
    model_store_info_t info = {};
    model_store_get_info(&info);

    const uint32_t cpu_hz = static_cast<uint32_t>(esp_clk_cpu_freq());
    const double proc_ms =
        (stats.cycles_mean == 0 || cpu_hz == 0) ? 0.0 : (static_cast<double>(stats.cycles_mean) * 1000.0) / cpu_hz;

    char name_buf[192];
    char detail_buf[224];
    char arch_buf[32];
    char loud_buf[32];
    uint32_t border_hex = 0x262F3F;
    uint32_t meta_border_hex = 0x262F3F;
    uint32_t text_hex = 0x8A94A6;

    char ir_tag[64];
#ifdef CONFIG_ESP_NAM_CAB_IR
    ir_store_info_t ir_info = {};
    ir_store_get_info(&ir_info);
    if (ir_info.loaded) {
        snprintf(ir_tag, sizeof(ir_tag), "Cab IR: %s", stats.ir_enabled ? "ON" : "MUTED");
    } else {
        snprintf(ir_tag, sizeof(ir_tag), "Cab IR: OFF");
    }
#else
    snprintf(ir_tag, sizeof(ir_tag), "Cab IR: N/A");
#endif

    if (info.loading) {
        const char *stg = info.loading_stage[0] != '\0' ? info.loading_stage : "Loading model...";
        snprintf(name_buf, sizeof(name_buf), "%s", stg);
        snprintf(detail_buf, sizeof(detail_buf), "%s  (%s)", stg, info.pending_name);
        snprintf(arch_buf, sizeof(arch_buf), "LOAD %d%%", info.loading_pct);
        snprintf(loud_buf, sizeof(loud_buf), "WAIT");
        border_hex = 0x5CC8FF;
        text_hex = 0x8CCBFF;
    } else if (info.loaded) {
        snprintf(name_buf, sizeof(name_buf), "%s", info.name);
        const char *rt_state = "BYPASS";
        if (stats.bypass == 0) {
            if (stats.output_nam != 0) {
                rt_state = "LIVE RISCV PIE";
            } else {
                rt_state = "OVER BUDGET (DRY)";
            }
        }
        const char *cache_lbl =
            info.from_p4cache ? (info.channels == 3 ? "(.lite.p4cache)" : "(.p4cache)") : "(cal)";
        snprintf(detail_buf, sizeof(detail_buf), "%s  |  %dch %s  |  %s  |  %.2f / 1.33 ms  |  Out %+.1f dB",
                 rt_state, info.channels, cache_lbl, ir_tag, proc_ms, stats.output_gain_db);
        if (info.is_slimmable) {
            if (info.channels == 3) {
                snprintf(arch_buf, sizeof(arch_buf), "PIE 3ch LITE");
                snprintf(loud_buf, sizeof(loud_buf), "TAP 8ch FULL");
            } else {
                snprintf(arch_buf, sizeof(arch_buf), "PIE 8ch FULL");
                snprintf(loud_buf, sizeof(loud_buf), "TAP 3ch LITE");
            }
            meta_border_hex = 0x2EA8FF;
        } else {
            snprintf(arch_buf, sizeof(arch_buf), "PIE %dch", info.channels);
            snprintf(loud_buf, sizeof(loud_buf), "RMS %.4f", info.rms_error);
        }
        border_hex = (stats.bypass == 0 && stats.output_nam == 0 && stats.nam_blocks > 0) ? 0xE6A23C : 0x2EA8FF;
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
        const char *in_tag = stats.in_route_active == AUDIO_ROUTE_USB ? "USB" : "I2S";
        const char *out_tag = stats.out_route_active == AUDIO_ROUTE_USB ? "USB" : "I2S";
        char dry_tag[40];
        if (stats.bypass != 0) {
            snprintf(dry_tag, sizeof(dry_tag), "Dry %s->%s Bypass", in_tag, out_tag);
        } else {
            snprintf(dry_tag, sizeof(dry_tag), "Active %s->%s (no amp)", in_tag, out_tag);
        }
        snprintf(detail_buf, sizeof(detail_buf),
                 "%s  |  %s  |  Tap folder or < > to load .nam / .wav",
                 dry_tag, ir_tag);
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
    if (meta_border_hex != s_meta_border_hex) {
        s_meta_border_hex = meta_border_hex;
        lv_obj_set_style_border_color(s_nam_meta_btn, lv_color_hex(meta_border_hex), 0);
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

#ifdef CONFIG_ESP_NAM_CAB_IR
static void update_ir_bar_state(const audio_task_stats &stats)
{
    if (s_ir_name_label == nullptr) {
        return;
    }

    ir_store_info_t info = {};
    ir_store_get_info(&info);

    char name_buf[192];
    char top_buf[32];
    char sub_buf[32];
    uint32_t border_hex = 0x262F3F;
    uint32_t meta_border_hex = 0x262F3F;
    uint32_t text_hex = 0x8A94A6;

    if (info.loading) {
        snprintf(name_buf, sizeof(name_buf), "Loading IR: %s...", info.pending_name);
        snprintf(top_buf, sizeof(top_buf), "LOADING");
        snprintf(sub_buf, sizeof(sub_buf), "WAIT");
        border_hex = 0x5CC8FF;
        text_hex = 0x8CCBFF;
    } else if (info.loaded) {
        snprintf(name_buf, sizeof(name_buf), "%s", info.name);
        snprintf(top_buf, sizeof(top_buf), "%lu TAPS", static_cast<unsigned long>(info.active_taps));
        if (stats.ir_enabled != 0) {
            if (info.resampled) {
                snprintf(sub_buf, sizeof(sub_buf), "%.0fk->48k", info.wav_sample_rate_hz / 1000.0);
            } else {
                snprintf(sub_buf, sizeof(sub_buf), "IR ON");
            }
            border_hex = 0x2EA8FF;
            meta_border_hex = 0x2EA8FF;
            text_hex = 0xF2F6FA;
        } else {
            snprintf(sub_buf, sizeof(sub_buf), "IR MUTED");
            border_hex = 0x6E7C94;
            meta_border_hex = 0xE6A23C;
            text_hex = 0x9BB2CC;
        }
    } else if (info.has_error) {
        snprintf(name_buf, sizeof(name_buf), "Error: %s", info.error_msg);
        snprintf(top_buf, sizeof(top_buf), "IR ERR");
        snprintf(sub_buf, sizeof(sub_buf), "--");
        border_hex = 0xE05252;
        text_hex = 0xFF8080;
    } else {
        snprintf(name_buf, sizeof(name_buf), "Select IR...");
        snprintf(top_buf, sizeof(top_buf), "NO CAB IR");
        snprintf(sub_buf, sizeof(sub_buf), "FLAT");
    }

    if (strcmp(name_buf, s_last_ir_text) != 0) {
        snprintf(s_last_ir_text, sizeof(s_last_ir_text), "%s", name_buf);
        lv_label_set_text(s_ir_name_label, name_buf);
        lv_obj_set_style_text_color(s_ir_name_label, lv_color_hex(text_hex), 0);
    } else if (info.loaded) {
        lv_obj_set_style_text_color(s_ir_name_label, lv_color_hex(text_hex), 0);
    }
    if (border_hex != s_ir_border_hex) {
        s_ir_border_hex = border_hex;
        lv_obj_set_style_border_color(s_ir_field_btn, lv_color_hex(border_hex), 0);
    }
    if (meta_border_hex != s_ir_meta_border_hex) {
        s_ir_meta_border_hex = meta_border_hex;
        lv_obj_set_style_border_color(s_ir_meta_btn, lv_color_hex(meta_border_hex), 0);
    }
    if (strcmp(top_buf, s_last_ir_top_text) != 0) {
        snprintf(s_last_ir_top_text, sizeof(s_last_ir_top_text), "%s", top_buf);
        lv_label_set_text(s_ir_top_label, top_buf);
    }
    if (strcmp(sub_buf, s_last_ir_sub_text) != 0) {
        snprintf(s_last_ir_sub_text, sizeof(s_last_ir_sub_text), "%s", sub_buf);
        lv_label_set_text(s_ir_sub_label, sub_buf);
    }
}
#endif /* CONFIG_ESP_NAM_CAB_IR */

static void update_settings_modal_text(const audio_task_stats &stats)
{
    if (s_settings_backdrop == nullptr || s_settings_body_label == nullptr || lv_obj_is_hidden(s_settings_backdrop)) {
        return;
    }

    model_store_info_t info = {};
    model_store_get_info(&info);
    ir_store_info_t ir_info = {};
    ir_store_get_info(&ir_info);
    uac_audio_status_t uac = {};
    usb_audio_get_status(&uac);

    const uint32_t cpu_hz = static_cast<uint32_t>(esp_clk_cpu_freq());
    const double proc_ms =
        (stats.cycles_mean == 0 || cpu_hz == 0) ? 0.0 : (static_cast<double>(stats.cycles_mean) * 1000.0) / cpu_hz;
    const double max_ms =
        (stats.cycles_max == 0 || cpu_hz == 0) ? 0.0 : (static_cast<double>(stats.cycles_max) * 1000.0) / cpu_hz;
    const double ir_ms =
        (stats.ir_cycles == 0 || cpu_hz == 0) ? 0.0 : (static_cast<double>(stats.ir_cycles) * 1000.0) / cpu_hz;
    const double total_lat_ms = compute_active_latency_ms(stats, uac);

    char usb_rx_line[176];
    char usb_tx_line[176];
#ifdef CONFIG_ESP_NAM_USB_AUDIO
    if (uac.rx.connected && uac.rx.format_supported) {
        snprintf(usb_rx_line, sizeof(usb_rx_line),
                 "UAC%u %s \"%.20s\" (%04x:%04x)  48k / %ub (%uB) / %uch [Ch%d]  Fill %" PRIu32 "f  U/O %" PRIu32
                 "/%" PRIu32,
                 uac.rx.uac_version ? uac.rx.uac_version : 1U, uac.rx.high_speed ? "HS" : "FS",
                 uac.rx.product, uac.rx.vid, uac.rx.pid, uac.rx.bit_resolution, uac.rx.subframe_size, uac.rx.channels,
                 stats.usb_in_ch, uac.rx.ring_fill_frames, uac.rx.underruns, uac.rx.overruns);
    } else if (uac.rx.connected) {
        snprintf(usb_rx_line, sizeof(usb_rx_line), "UAC%u %s \"%.24s\" (%04x:%04x)  Unsupported (no 48 kHz PCM)",
                 uac.rx.uac_version ? uac.rx.uac_version : 1U, uac.rx.high_speed ? "HS" : "FS",
                 uac.rx.product, uac.rx.vid, uac.rx.pid);
    } else {
        snprintf(usb_rx_line, sizeof(usb_rx_line), "Disconnected (OTG_HS Type-C/A)   |   Selected Input: Ch %d",
                 stats.usb_in_ch);
    }

    if (uac.tx.connected && uac.tx.format_supported) {
        snprintf(usb_tx_line, sizeof(usb_tx_line),
                 "UAC%u %s \"%.20s\" (%04x:%04x)  48k / %ub (%uB) / %uch [Vol %d%%]  Fill %" PRIu32 "f  U/O %" PRIu32
                 "/%" PRIu32,
                 uac.tx.uac_version ? uac.tx.uac_version : 1U, uac.tx.high_speed ? "HS" : "FS",
                 uac.tx.product, uac.tx.vid, uac.tx.pid, uac.tx.bit_resolution, uac.tx.subframe_size, uac.tx.channels,
                 stats.usb_out_vol, uac.tx.ring_fill_frames, uac.tx.underruns, uac.tx.overruns);
    } else if (uac.tx.connected) {
        snprintf(usb_tx_line, sizeof(usb_tx_line), "UAC%u %s \"%.24s\" (%04x:%04x)  Unsupported (no 48 kHz PCM)",
                 uac.tx.uac_version ? uac.tx.uac_version : 1U, uac.tx.high_speed ? "HS" : "FS",
                 uac.tx.product, uac.tx.vid, uac.tx.pid);
    } else {
        snprintf(usb_tx_line, sizeof(usb_tx_line), "Disconnected (OTG_HS Type-C/A)   |   Output Volume: %d%%",
                 stats.usb_out_vol);
    }
#else
    snprintf(usb_rx_line, sizeof(usb_rx_line), "Disabled (CONFIG_ESP_NAM_USB_AUDIO=n)");
    snprintf(usb_tx_line, sizeof(usb_tx_line), "Disabled (CONFIG_ESP_NAM_USB_AUDIO=n)");
#endif

    char cal_line[140];
    if (info.loading) {
        snprintf(cal_line, sizeof(cal_line), "Status: %s", info.loading_stage);
    } else if (info.loaded) {
        const char *hit_s =
            info.from_p4cache ? (info.channels == 3 ? ".lite.p4cache HIT" : ".p4cache HIT") : "Freshly Calibrated";
        snprintf(cal_line, sizeof(cal_line),
                 "Calibration: %s   |   RMS Error vs Float: %.6f   |   Channels: %d (slim %.2f)", hit_s,
                 info.rms_error, info.channels, info.slim_value);
    } else {
        snprintf(cal_line, sizeof(cal_line), "Status: Idle (no model loaded)");
    }

    char ir_line[512];
#ifdef CONFIG_ESP_NAM_CAB_IR
    if (ir_info.loaded) {
        const unsigned long sr_khz =
            (ir_info.wav_sample_rate_hz > 0.0 && ir_info.wav_sample_rate_hz < 999000.0)
                ? static_cast<unsigned long>(lround(ir_info.wav_sample_rate_hz / 1000.0))
                : 48ul;
        const unsigned long ir_us = static_cast<unsigned long>(lround(ir_ms * 1000.0));
        snprintf(ir_line, sizeof(ir_line), "%.44s (%s)   |   %lu / %d taps (%s, %luk%s, %lu.%03lu ms)", ir_info.name,
                 stats.ir_enabled ? "ON" : "MUTED", static_cast<unsigned long>(ir_info.active_taps), CAB_IR_MAX_TAPS,
                 ir_info.in_sram ? "L2MEM" : "PSRAM", sr_khz, ir_info.resampled ? "->48k" : "", ir_us / 1000ul,
                 ir_us % 1000ul);
    } else {
        snprintf(ir_line, sizeof(ir_line), "None (max %d taps)   |   FIR Self-Test: %s (max err %.6f)",
                 CAB_IR_MAX_TAPS, ir_info.self_test_ok ? "PASS" : "FAIL", ir_info.self_test_max_err);
    }
#else
    (void)ir_ms;
    snprintf(ir_line, sizeof(ir_line), "Disabled (CONFIG_ESP_NAM_CAB_IR=n)");
#endif

    char eq_line[160];
#ifdef CONFIG_ESP_NAM_TONE_EQ
    snprintf(eq_line, sizeof(eq_line), "%s   |   Bass %.1f (%+.1f dB)  Mid %.1f (%+.1f dB)  Treble %.1f (%+.1f dB)",
             stats.eq_enabled ? "ON" : "OFF", static_cast<double>(stats.eq_bass),
             static_cast<double>(eq_dial_to_db_local(stats.eq_bass)), static_cast<double>(stats.eq_mid),
             static_cast<double>(eq_dial_to_db_local(stats.eq_mid)), static_cast<double>(stats.eq_treble),
             static_cast<double>(eq_dial_to_db_local(stats.eq_treble)));
#else
    snprintf(eq_line, sizeof(eq_line), "Disabled (CONFIG_ESP_NAM_TONE_EQ=n)");
#endif

    char pie_line[64];
    snprintf(pie_line, sizeof(pie_line), "PIE 3ch/8ch Self-Test: %s (max diff %d LSB)",
             info.pie_self_test_ok ? "PASS" : "FAIL", info.pie_self_test_diff);

    char in_act_buf[24];
    char out_act_buf[24];
    if (stats.in_route_active == AUDIO_ROUTE_USB) {
        if (uac.rx.connected && uac.rx.uac_version >= 1U) {
            snprintf(in_act_buf, sizeof(in_act_buf), "USB UAC %u.0 (%s)",
                     uac.rx.uac_version, uac.rx.high_speed ? "HS" : "FS");
        } else {
            snprintf(in_act_buf, sizeof(in_act_buf), "USB UAC");
        }
    } else {
        snprintf(in_act_buf, sizeof(in_act_buf), "M144 I2S");
    }
    if (stats.out_route_active == AUDIO_ROUTE_USB) {
        if (uac.tx.connected && uac.tx.uac_version >= 1U) {
            snprintf(out_act_buf, sizeof(out_act_buf), "USB UAC %u.0 (%s)",
                     uac.tx.uac_version, uac.tx.high_speed ? "HS" : "FS");
        } else {
            snprintf(out_act_buf, sizeof(out_act_buf), "USB UAC");
        }
    } else {
        snprintf(out_act_buf, sizeof(out_act_buf), "M144 I2S");
    }
    const char *in_act_s = in_act_buf;
    const char *out_act_s = out_act_buf;
#ifdef CONFIG_ESP_NAM_CODEC
    const char *codec_s = stats.i2s_available ? "Online (ES8388 @ 0x10)" : "Offline";
#else
    const char *codec_s = "Disabled";
#endif

    lv_label_set_text_fmt(
        s_settings_body_label,
        "Audio Routing:      IN: %s   |   OUT: %s   |   ES8388: %s\n"
        "USB Host RX (In):   %s\n"
        "USB Host TX (Out):  %s\n"
        "Active Engine:      %s   |   %s\n"
        "Active Model:       %s\n"
        "%s\n"
        "Cabinet IR:         %s\n"
        "3-Band EQ:          %s\n"
        "Block Processing:   %.3f ms mean  (%.3f ms peak)  /  1.333 ms budget  (%lu / %lu cyc @ %lu MHz)\n"
        "Active Latency:     %.2f ms   |   CPU0 %d%%  CPU1 %d%%   |   Played %lu  Missed %lu  I2S Err %lu\n"
        "Free Memory:        Internal %.1f KB (L2MEM DMA %.1f KB)   |   Hex PSRAM %.1f MB",
        in_act_s, out_act_s, codec_s, usb_rx_line, usb_tx_line, info.engine, pie_line,
        info.loading ? info.pending_name : info.name, cal_line, ir_line, eq_line, proc_ms, max_ms,
        static_cast<unsigned long>(stats.cycles_mean), static_cast<unsigned long>(stats.budget_cycles),
        static_cast<unsigned long>(cpu_hz / 1000000u), total_lat_ms, stats.cpu0_busy_pct, stats.cpu1_busy_pct,
        static_cast<unsigned long>(stats.nam_played), static_cast<unsigned long>(stats.missed),
        static_cast<unsigned long>(stats.io_errors),
        static_cast<double>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)) / 1024.0,
        static_cast<double>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT)) / 1024.0,
        static_cast<double>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)) / (1024.0 * 1024.0));
}

static void on_settings_open_clicked(lv_event_t *e)
{
    (void)e;
    if (s_settings_backdrop == nullptr) {
        return;
    }
    lv_obj_set_hidden(s_settings_backdrop, false);
    audio_task_stats st = {};
    audio_task_copy_stats(&st);
    update_settings_modal_text(st);
}

static void close_settings_modal(void)
{
    if (s_settings_backdrop != nullptr) {
        lv_obj_set_hidden(s_settings_backdrop, true);
        s_tick_div = 0;
    }
}

static void on_settings_close_clicked(lv_event_t *e)
{
    (void)e;
    close_settings_modal();
}

static void on_settings_backdrop_clicked(lv_event_t *e)
{
    if (lv_event_get_target_obj(e) == s_settings_backdrop) {
        close_settings_modal();
    }
}

static void on_settings_reset_clicked(lv_event_t *e)
{
    (void)e;
    audio_task_reset_perf_stats();
    audio_task_stats st = {};
    audio_task_copy_stats(&st);
    update_settings_modal_text(st);
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);

    s_cached_gate_en = stats.gate_enabled;
    s_cached_gate_rel_ms = stats.gate_release_ms;
    s_cached_eq_en = stats.eq_enabled;

    const bool browser_open = (s_modal_backdrop != nullptr) && !lv_obj_is_hidden(s_modal_backdrop);
    const bool settings_open = (s_settings_backdrop != nullptr) && !lv_obj_is_hidden(s_settings_backdrop);
    sample_fps_window(stats, browser_open || settings_open);
    if (browser_open || settings_open) {
        s_tick_div++;
        if (browser_open) {
            const uint32_t cur_gen = (s_browser_mode == BrowserMode::Nam) ? model_store_get_catalog_gen()
                                                                          : ir_store_get_catalog_gen();
            sdcard_status_t sd = {};
            sdcard_get_cached_status(&sd);
            if (cur_gen != s_modal_shown_gen || (s_modal_rescan_pending && !sd.probing)) {
                s_modal_rescan_pending = false;
                populate_browser_modal();
            }
        }
        if (settings_open && (s_tick_div % 5u) == 1u) {
            if (s_usb_ch_lbl != nullptr && stats.usb_in_ch != s_last_usb_ch) {
                s_last_usb_ch = stats.usb_in_ch;
                lv_label_set_text_fmt(s_usb_ch_lbl, "USB In: Ch %d", stats.usb_in_ch);
            }
            update_settings_modal_text(stats);
        }
        return;
    }

    update_meter(&s_in_meter, stats.input_peak_db);
    update_meter(&s_out_meter, stats.output_peak_db);
    apply_bypass_visual(stats.bypass);

    sync_knob_from_value(&s_input_knob, stats.input_gain_db);
#ifdef CONFIG_ESP_NAM_NOISE_GATE
    sync_knob_from_value(&s_thresh_knob, stats.gate_threshold_db);
#endif
#ifdef CONFIG_ESP_NAM_TONE_EQ
    sync_knob_from_value(&s_bass_knob, stats.eq_bass);
    sync_knob_from_value(&s_mid_knob, stats.eq_mid);
    sync_knob_from_value(&s_treble_knob, stats.eq_treble);
#endif
    sync_knob_from_value(&s_output_knob, stats.output_trim_db);

#ifdef CONFIG_ESP_NAM_NOISE_GATE
    if (stats.gate_enabled != s_last_gate_en && !lv_obj_has_state(s_gate_switch, LV_STATE_PRESSED)) {
        s_last_gate_en = stats.gate_enabled;
        s_syncing_controls = true;
        lv_obj_set_checked(s_gate_switch, stats.gate_enabled != 0);
        s_syncing_controls = false;
    }
#endif

#ifdef CONFIG_ESP_NAM_TONE_EQ
    if (stats.eq_enabled != s_last_eq_en && s_eq_switch != nullptr &&
        !lv_obj_has_state(s_eq_switch, LV_STATE_PRESSED)) {
        s_last_eq_en = stats.eq_enabled;
        s_syncing_controls = true;
        lv_obj_set_checked(s_eq_switch, stats.eq_enabled != 0);
        s_syncing_controls = false;
        update_eq_state_badge(stats.eq_enabled);
    }
#endif

#ifdef CONFIG_ESP_NAM_NOISE_GATE
    const int gate_vis = (stats.gate_enabled == 0) ? 0 : (stats.gate_open ? 2 : 1);
    if (gate_vis != s_last_gate_state) {
        s_last_gate_state = gate_vis;
        if (gate_vis == 0) {
            lv_label_set_text(s_gate_state_lbl, "OFF");
            lv_obj_set_style_text_color(s_gate_state_lbl, lv_color_hex(0x6E7C94), 0);
        } else if (gate_vis == 2) {
            lv_label_set_text(s_gate_state_lbl, "OPEN");
            lv_obj_set_style_text_color(s_gate_state_lbl, lv_color_hex(0x48D597), 0);
        } else {
            lv_label_set_text(s_gate_state_lbl, "MUTED");
            lv_obj_set_style_text_color(s_gate_state_lbl, lv_color_hex(0xE6A23C), 0);
        }
    }
#endif

    s_tick_div++;
    if ((s_tick_div % 5u) == 1u) {
        uac_audio_status_t uac = {};
        usb_audio_get_status(&uac);
        update_route_pills(stats, uac);
        update_nam_bar_state(stats);
#ifdef CONFIG_ESP_NAM_CAB_IR
        update_ir_bar_state(stats);
#endif
        sync_fps_label(stats, false);

        char tel[192];
        const unsigned long usb_uo = static_cast<unsigned long>(uac.rx.underruns + uac.rx.overruns +
                                                                uac.tx.underruns + uac.tx.overruns);
        snprintf(tel, sizeof(tel),
                 "Missed: %lu  |  IO Err: %lu  |  USB U/O: %lu",
                 static_cast<unsigned long>(stats.missed), static_cast<unsigned long>(stats.io_errors), usb_uo);
        if (strcmp(tel, s_last_telemetry_text) != 0) {
            snprintf(s_last_telemetry_text, sizeof(s_last_telemetry_text), "%s", tel);
            lv_label_set_text(s_telemetry_label, tel);
        }
    }
}

static void build_nam_selector_bar(lv_obj_t *rack)
{
    lv_obj_t *bar = lv_obj_create(rack);
#ifdef CONFIG_ESP_NAM_CAB_IR
    lv_obj_set_pos(bar, 0, 394);
#else
    lv_obj_set_pos(bar, 0, 430);
#endif
    lv_obj_set_size(bar, 806, 66);
    lv_obj_set_scrollable(bar, false);
    lv_obj_set_style_bg_color(bar, lv_color_hex(0x101318), 0);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(bar, lv_color_hex(0x262D3B), 0);
    lv_obj_set_style_border_width(bar, 1, 0);
    lv_obj_set_style_radius(bar, 12, 0);
    lv_obj_set_style_pad_hor(bar, 12, 0);
    lv_obj_set_style_pad_ver(bar, 8, 0);
    lv_obj_set_style_pad_column(bar, 8, 0);
    lv_obj_set_flex_flow(bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *amp_badge = lv_obj_create(bar);
    lv_obj_set_size(amp_badge, 66, 48);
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

    (void)create_bar_icon_btn(bar, 48, 48, LV_SYMBOL_DIRECTORY, on_nam_browse_clicked);
    (void)create_bar_icon_btn(bar, 48, 48, LV_SYMBOL_LEFT, on_nam_prev_clicked);
    (void)create_bar_icon_btn(bar, 48, 48, LV_SYMBOL_RIGHT, on_nam_next_clicked);

    s_nam_field_btn = lv_button_create(bar);
    lv_obj_set_size(s_nam_field_btn, 362, 48);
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
    lv_obj_set_width(s_nam_name_label, 332);
    lv_label_set_long_mode(s_nam_name_label, LV_LABEL_LONG_SCROLL_CIRCULAR);
    lv_obj_set_style_text_font(s_nam_name_label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_nam_name_label, lv_color_hex(0x8A94A6), 0);
    lv_obj_align(s_nam_name_label, LV_ALIGN_LEFT_MID, 0, 0);

    (void)create_bar_icon_btn(bar, 48, 48, LV_SYMBOL_CLOSE, on_nam_clear_clicked);

    /* Right slimmable size / architecture button (toggles 3ch LITE <-> 8ch FULL) */
    s_nam_meta_btn = lv_button_create(bar);
    lv_obj_set_size(s_nam_meta_btn, 114, 48);
    lv_obj_set_style_bg_color(s_nam_meta_btn, lv_color_hex(0x141923), 0);
    lv_obj_set_style_bg_color(s_nam_meta_btn, lv_color_hex(0x233852), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(s_nam_meta_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_nam_meta_btn, lv_color_hex(0x262F3F), 0);
    lv_obj_set_style_border_width(s_nam_meta_btn, 1, 0);
    lv_obj_set_style_radius(s_nam_meta_btn, 10, 0);
    lv_obj_set_style_shadow_width(s_nam_meta_btn, 0, 0);
    lv_obj_set_style_pad_all(s_nam_meta_btn, 4, 0);
    lv_obj_set_style_pad_row(s_nam_meta_btn, 2, 0);
    lv_obj_set_flex_flow(s_nam_meta_btn, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_nam_meta_btn, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(s_nam_meta_btn, on_slim_pill_clicked, LV_EVENT_CLICKED, nullptr);

    s_nam_arch_label = lv_label_create(s_nam_meta_btn);
    lv_label_set_text(s_nam_arch_label, "NO MODEL");
    lv_obj_set_style_text_font(s_nam_arch_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_nam_arch_label, lv_color_hex(0x5CC8FF), 0);

    s_nam_loud_label = lv_label_create(s_nam_meta_btn);
    lv_label_set_text(s_nam_loud_label, "BYPASS");
    lv_obj_set_style_text_font(s_nam_loud_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_nam_loud_label, lv_color_hex(0x8A94A6), 0);
}

#ifdef CONFIG_ESP_NAM_CAB_IR
static void build_ir_selector_bar(lv_obj_t *rack)
{
    lv_obj_t *bar = lv_obj_create(rack);
    lv_obj_set_pos(bar, 0, 468);
    lv_obj_set_size(bar, 806, 66);
    lv_obj_set_scrollable(bar, false);
    lv_obj_set_style_bg_color(bar, lv_color_hex(0x101318), 0);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(bar, lv_color_hex(0x262D3B), 0);
    lv_obj_set_style_border_width(bar, 1, 0);
    lv_obj_set_style_radius(bar, 12, 0);
    lv_obj_set_style_pad_hor(bar, 12, 0);
    lv_obj_set_style_pad_ver(bar, 8, 0);
    lv_obj_set_style_pad_column(bar, 8, 0);
    lv_obj_set_flex_flow(bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *cab_badge = lv_obj_create(bar);
    lv_obj_set_size(cab_badge, 66, 48);
    lv_obj_set_scrollable(cab_badge, false);
    lv_obj_set_style_bg_color(cab_badge, lv_color_hex(0x14263B), 0);
    lv_obj_set_style_bg_opa(cab_badge, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(cab_badge, lv_color_hex(0x2EA8FF), 0);
    lv_obj_set_style_border_width(cab_badge, 1, 0);
    lv_obj_set_style_radius(cab_badge, 10, 0);
    lv_obj_set_style_pad_all(cab_badge, 0, 0);

    lv_obj_t *cab_lbl = lv_label_create(cab_badge);
    lv_label_set_text(cab_lbl, LV_SYMBOL_VOLUME_MAX " CAB");
    lv_obj_set_style_text_font(cab_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(cab_lbl, lv_color_hex(0x5CC8FF), 0);
    lv_obj_center(cab_lbl);

    (void)create_bar_icon_btn(bar, 48, 48, LV_SYMBOL_DIRECTORY, on_ir_browse_clicked);
    (void)create_bar_icon_btn(bar, 48, 48, LV_SYMBOL_LEFT, on_ir_prev_clicked);
    (void)create_bar_icon_btn(bar, 48, 48, LV_SYMBOL_RIGHT, on_ir_next_clicked);

    s_ir_field_btn = lv_button_create(bar);
    lv_obj_set_size(s_ir_field_btn, 362, 48);
    lv_obj_set_style_bg_color(s_ir_field_btn, lv_color_hex(0x0A0D12), 0);
    lv_obj_set_style_bg_opa(s_ir_field_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_ir_field_btn, lv_color_hex(0x262F3F), 0);
    lv_obj_set_style_border_width(s_ir_field_btn, 1, 0);
    lv_obj_set_style_radius(s_ir_field_btn, 10, 0);
    lv_obj_set_style_shadow_width(s_ir_field_btn, 0, 0);
    lv_obj_set_style_pad_hor(s_ir_field_btn, 14, 0);
    lv_obj_add_event_cb(s_ir_field_btn, on_ir_browse_clicked, LV_EVENT_CLICKED, nullptr);

    s_ir_name_label = lv_label_create(s_ir_field_btn);
    lv_label_set_text(s_ir_name_label, "Select IR...");
    lv_obj_set_width(s_ir_name_label, 332);
    lv_label_set_long_mode(s_ir_name_label, LV_LABEL_LONG_SCROLL_CIRCULAR);
    lv_obj_set_style_text_font(s_ir_name_label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_ir_name_label, lv_color_hex(0x8A94A6), 0);
    lv_obj_align(s_ir_name_label, LV_ALIGN_LEFT_MID, 0, 0);

    (void)create_bar_icon_btn(bar, 48, 48, LV_SYMBOL_CLOSE, on_ir_clear_clicked);

    /* Right Cabinet IR taps / quick ON-MUTE toggle button */
    s_ir_meta_btn = lv_button_create(bar);
    lv_obj_set_size(s_ir_meta_btn, 114, 48);
    lv_obj_set_style_bg_color(s_ir_meta_btn, lv_color_hex(0x141923), 0);
    lv_obj_set_style_bg_color(s_ir_meta_btn, lv_color_hex(0x233852), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(s_ir_meta_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_ir_meta_btn, lv_color_hex(0x262F3F), 0);
    lv_obj_set_style_border_width(s_ir_meta_btn, 1, 0);
    lv_obj_set_style_radius(s_ir_meta_btn, 10, 0);
    lv_obj_set_style_shadow_width(s_ir_meta_btn, 0, 0);
    lv_obj_set_style_pad_all(s_ir_meta_btn, 4, 0);
    lv_obj_set_style_pad_row(s_ir_meta_btn, 2, 0);
    lv_obj_set_flex_flow(s_ir_meta_btn, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_ir_meta_btn, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(s_ir_meta_btn, on_ir_meta_clicked, LV_EVENT_CLICKED, nullptr);

    s_ir_top_label = lv_label_create(s_ir_meta_btn);
    lv_label_set_text(s_ir_top_label, "NO CAB IR");
    lv_obj_set_style_text_font(s_ir_top_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_ir_top_label, lv_color_hex(0x5CC8FF), 0);

    s_ir_sub_label = lv_label_create(s_ir_meta_btn);
    lv_label_set_text(s_ir_sub_label, "FLAT");
    lv_obj_set_style_text_font(s_ir_sub_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_ir_sub_label, lv_color_hex(0x8A94A6), 0);
}
#endif /* CONFIG_ESP_NAM_CAB_IR */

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

    s_modal_hdr_label = lv_label_create(top);
    lv_label_set_text(s_modal_hdr_label, LV_SYMBOL_DIRECTORY "  Select NAM Model (/sdcard)");
    lv_obj_set_style_text_font(s_modal_hdr_label, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(s_modal_hdr_label, lv_color_hex(0xF2F6FA), 0);
    lv_obj_align(s_modal_hdr_label, LV_ALIGN_LEFT_MID, 0, 0);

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

static void build_settings_modal(lv_obj_t *scr)
{
    s_settings_backdrop = lv_obj_create(scr);
    lv_obj_set_pos(s_settings_backdrop, 0, 0);
    lv_obj_set_size(s_settings_backdrop, 1024, 600);
    lv_obj_set_scrollable(s_settings_backdrop, false);
    lv_obj_set_style_bg_color(s_settings_backdrop, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_settings_backdrop, LV_OPA_70, 0);
    lv_obj_set_style_border_width(s_settings_backdrop, 0, 0);
    lv_obj_set_style_radius(s_settings_backdrop, 0, 0);
    lv_obj_set_hidden(s_settings_backdrop, true);
    lv_obj_add_event_cb(s_settings_backdrop, on_settings_backdrop_clicked, LV_EVENT_CLICKED, nullptr);

    lv_obj_t *card = lv_obj_create(s_settings_backdrop);
    lv_obj_set_size(card, 796, 512);
    lv_obj_center(card);
    lv_obj_set_scrollable(card, false);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x161A22), 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(0x2EA8FF), 0);
    lv_obj_set_style_border_width(card, 2, 0);
    lv_obj_set_style_radius(card, 16, 0);
    lv_obj_set_style_pad_all(card, 20, 0);

    lv_obj_t *top = lv_obj_create(card);
    lv_obj_set_pos(top, 0, 0);
    lv_obj_set_size(top, 752, 46);
    lv_obj_set_scrollable(top, false);
    lv_obj_set_style_bg_opa(top, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(top, 0, 0);
    lv_obj_set_style_pad_all(top, 0, 0);

    lv_obj_t *hdr = lv_label_create(top);
    lv_label_set_text(hdr, LV_SYMBOL_SETTINGS "  ESP-NAM Engine & Telemetry");
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(hdr, lv_color_hex(0xF2F6FA), 0);
    lv_obj_align(hdr, LV_ALIGN_LEFT_MID, 0, 0);

    s_usb_ch_btn = lv_button_create(top);
    lv_obj_set_size(s_usb_ch_btn, 126, 40);
    lv_obj_align(s_usb_ch_btn, LV_ALIGN_RIGHT_MID, -186, 0);
    lv_obj_set_style_bg_color(s_usb_ch_btn, lv_color_hex(0x1B2432), 0);
    lv_obj_set_style_border_color(s_usb_ch_btn, lv_color_hex(0x2EA8FF), 0);
    lv_obj_set_style_border_width(s_usb_ch_btn, 1, 0);
    lv_obj_set_style_radius(s_usb_ch_btn, 10, 0);
    lv_obj_set_style_shadow_width(s_usb_ch_btn, 0, 0);
    lv_obj_add_event_cb(s_usb_ch_btn, on_usb_ch_clicked, LV_EVENT_CLICKED, nullptr);

    s_usb_ch_lbl = lv_label_create(s_usb_ch_btn);
    lv_label_set_text(s_usb_ch_lbl, "USB In: Ch 1");
    lv_obj_set_style_text_font(s_usb_ch_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_usb_ch_lbl, lv_color_hex(0xD8E2F0), 0);
    lv_obj_center(s_usb_ch_lbl);
#ifndef CONFIG_ESP_NAM_USB_AUDIO
    lv_obj_set_hidden(s_usb_ch_btn, true);
#endif

    lv_obj_t *rst_btn = lv_button_create(top);
    lv_obj_set_size(rst_btn, 126, 40);
    lv_obj_align(rst_btn, LV_ALIGN_RIGHT_MID, -52, 0);
    lv_obj_set_style_bg_color(rst_btn, lv_color_hex(0x1B2432), 0);
    lv_obj_set_style_border_color(rst_btn, lv_color_hex(0x2EA8FF), 0);
    lv_obj_set_style_border_width(rst_btn, 1, 0);
    lv_obj_set_style_radius(rst_btn, 10, 0);
    lv_obj_set_style_shadow_width(rst_btn, 0, 0);
    lv_obj_add_event_cb(rst_btn, on_settings_reset_clicked, LV_EVENT_CLICKED, nullptr);

    lv_obj_t *rst_lbl = lv_label_create(rst_btn);
    lv_label_set_text(rst_lbl, LV_SYMBOL_REFRESH " Reset Stats");
    lv_obj_set_style_text_font(rst_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(rst_lbl, lv_color_hex(0xD8E2F0), 0);
    lv_obj_center(rst_lbl);

    lv_obj_t *close_btn = create_bar_icon_btn(top, 42, 40, LV_SYMBOL_CLOSE, on_settings_close_clicked);
    lv_obj_align(close_btn, LV_ALIGN_RIGHT_MID, 0, 0);

    lv_obj_t *panel = lv_obj_create(card);
    lv_obj_set_pos(panel, 0, 56);
    lv_obj_set_size(panel, 752, 412);
    lv_obj_set_scrollable(panel, false);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0x0D1016), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(0x232A38), 0);
    lv_obj_set_style_border_width(panel, 1, 0);
    lv_obj_set_style_radius(panel, 12, 0);
    lv_obj_set_style_pad_all(panel, 16, 0);

    s_settings_body_label = lv_label_create(panel);
    lv_label_set_text(s_settings_body_label, "Initializing telemetry...");
    lv_obj_set_width(s_settings_body_label, 718);
    lv_obj_set_style_text_font(s_settings_body_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_settings_body_label, lv_color_hex(0xD8E2F0), 0);
    lv_obj_set_style_text_line_space(s_settings_body_label, 6, 0);
    lv_obj_align(s_settings_body_label, LV_ALIGN_TOP_LEFT, 0, 0);
}

void ui_init(lv_display_t *disp)
{
    if (disp == nullptr) {
        return;
    }
    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return;
    }

    audio_task_stats init_st = {};
    audio_task_copy_stats(&init_st);
    s_cached_gate_en = init_st.gate_enabled;
    s_cached_gate_rel_ms = init_st.gate_release_ms;
    s_cached_eq_en = init_st.eq_enabled;

    lv_obj_t *scr = lv_display_get_screen_active(disp);
    lv_obj_set_scrollable(scr, false);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0D0F12), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    build_meter_column(scr, 14, "IN", &s_in_meter);
    build_meter_column(scr, 948, "OUT", &s_out_meter);

    lv_obj_t *rack = lv_obj_create(scr);
    lv_obj_set_pos(rack, 88, 14);
    lv_obj_set_size(rack, 848, 572);
    lv_obj_set_scrollable(rack, false);
    lv_obj_set_style_bg_color(rack, lv_color_hex(0x171A21), 0);
    lv_obj_set_style_bg_opa(rack, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(rack, lv_color_hex(0x282E3B), 0);
    lv_obj_set_style_border_width(rack, 1, 0);
    lv_obj_set_style_radius(rack, 16, 0);
    lv_obj_set_style_pad_hor(rack, 20, 0);
    lv_obj_set_style_pad_ver(rack, 16, 0);

    /* Header bar */
    lv_obj_t *header = lv_obj_create(rack);
    lv_obj_set_pos(header, 0, 0);
    lv_obj_set_size(header, 806, 44);
    lv_obj_set_scrollable(header, false);
    lv_obj_set_style_bg_opa(header, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_pad_all(header, 0, 0);

    s_in_route_btn = lv_button_create(header);
    lv_obj_set_size(s_in_route_btn, 120, 38);
    lv_obj_align(s_in_route_btn, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_style_bg_color(s_in_route_btn, lv_color_hex(0x101318), 0);
    lv_obj_set_style_bg_opa(s_in_route_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_in_route_btn, lv_color_hex(0x2EA8FF), 0);
    lv_obj_set_style_border_width(s_in_route_btn, 1, 0);
    lv_obj_set_style_radius(s_in_route_btn, 10, 0);
    lv_obj_set_style_shadow_width(s_in_route_btn, 0, 0);
#if defined(CONFIG_ESP_NAM_CODEC) && defined(CONFIG_ESP_NAM_USB_AUDIO)
    lv_obj_add_event_cb(s_in_route_btn, on_in_route_clicked, LV_EVENT_CLICKED, nullptr);
#else
    lv_obj_set_clickable(s_in_route_btn, false);
#endif

    s_in_route_lbl = lv_label_create(s_in_route_btn);
    lv_label_set_text(s_in_route_lbl, "IN: I2S");
    lv_obj_set_style_text_font(s_in_route_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_in_route_lbl, lv_color_hex(0xD8E2F0), 0);
    lv_obj_center(s_in_route_lbl);

    lv_obj_t *fps_pill = lv_obj_create(header);
    lv_obj_set_size(fps_pill, 160, 38);
    lv_obj_align(fps_pill, LV_ALIGN_LEFT_MID, 128, 0);
    lv_obj_set_scrollable(fps_pill, false);
    lv_obj_set_clickable(fps_pill, false);
    lv_obj_set_style_bg_color(fps_pill, lv_color_hex(0x101318), 0);
    lv_obj_set_style_bg_opa(fps_pill, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(fps_pill, lv_color_hex(0x252B37), 0);
    lv_obj_set_style_border_width(fps_pill, 1, 0);
    lv_obj_set_style_radius(fps_pill, 10, 0);
    lv_obj_set_style_pad_all(fps_pill, 0, 0);

    char init_fps_txt[32];
    snprintf(init_fps_txt, sizeof(init_fps_txt), "-- fps | %d%% | %d%%",
             init_st.cpu0_busy_pct, init_st.cpu1_busy_pct);

    s_fps_lbl = lv_label_create(fps_pill);
    lv_label_set_text(s_fps_lbl, init_fps_txt);
    lv_obj_set_style_text_font(s_fps_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_fps_lbl, lv_color_hex(0x8A94A6), 0);
    lv_obj_center(s_fps_lbl);

    lv_obj_t *title = lv_label_create(header);
    lv_label_set_text(title, "ESP-NAM");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0xF2F6FA), 0);
    lv_obj_set_style_text_letter_space(title, 5, 0);
    lv_obj_align(title, LV_ALIGN_CENTER, -12, 0);

    lv_obj_t *rate_pill = lv_obj_create(header);
    lv_obj_set_size(rate_pill, 132, 38);
    lv_obj_align(rate_pill, LV_ALIGN_RIGHT_MID, -180, 0);
    lv_obj_set_scrollable(rate_pill, false);
    lv_obj_set_clickable(rate_pill, false);
    lv_obj_set_style_bg_color(rate_pill, lv_color_hex(0x101318), 0);
    lv_obj_set_style_bg_opa(rate_pill, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(rate_pill, lv_color_hex(0x252B37), 0);
    lv_obj_set_style_border_width(rate_pill, 1, 0);
    lv_obj_set_style_radius(rate_pill, 10, 0);
    lv_obj_set_style_pad_all(rate_pill, 0, 0);

    s_rate_lbl = lv_label_create(rate_pill);
    lv_label_set_text(s_rate_lbl, "48k | 3.27 ms");
    lv_obj_set_style_text_font(s_rate_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_rate_lbl, lv_color_hex(0x8A94A6), 0);
    lv_obj_center(s_rate_lbl);

    s_out_route_btn = lv_button_create(header);
    lv_obj_set_size(s_out_route_btn, 120, 38);
    lv_obj_align(s_out_route_btn, LV_ALIGN_RIGHT_MID, -52, 0);
    lv_obj_set_style_bg_color(s_out_route_btn, lv_color_hex(0x101318), 0);
    lv_obj_set_style_bg_opa(s_out_route_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_out_route_btn, lv_color_hex(0x2EA8FF), 0);
    lv_obj_set_style_border_width(s_out_route_btn, 1, 0);
    lv_obj_set_style_radius(s_out_route_btn, 10, 0);
    lv_obj_set_style_shadow_width(s_out_route_btn, 0, 0);
#if defined(CONFIG_ESP_NAM_CODEC) && defined(CONFIG_ESP_NAM_USB_AUDIO)
    lv_obj_add_event_cb(s_out_route_btn, on_out_route_clicked, LV_EVENT_CLICKED, nullptr);
#else
    lv_obj_set_clickable(s_out_route_btn, false);
#endif

    s_out_route_lbl = lv_label_create(s_out_route_btn);
    lv_label_set_text(s_out_route_lbl, "OUT: I2S");
    lv_obj_set_style_text_font(s_out_route_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_out_route_lbl, lv_color_hex(0xD8E2F0), 0);
    lv_obj_center(s_out_route_lbl);

    lv_obj_t *gear_btn = create_bar_icon_btn(header, 44, 38, LV_SYMBOL_SETTINGS, on_settings_open_clicked);
    lv_obj_align(gear_btn, LV_ALIGN_RIGHT_MID, 0, 0);

    /* Main control well: 6 rotary knobs + Noise Gate & EQ switches + Bypass */
    lv_obj_t *well = lv_obj_create(rack);
    lv_obj_set_pos(well, 0, 52);
    lv_obj_set_size(well, 806, 332);
    lv_obj_set_scrollable(well, false);
    lv_obj_set_style_bg_color(well, lv_color_hex(0x11141A), 0);
    lv_obj_set_style_bg_opa(well, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(well, lv_color_hex(0x222834), 0);
    lv_obj_set_style_border_width(well, 1, 0);
    lv_obj_set_style_radius(well, 14, 0);
    lv_obj_set_style_pad_all(well, 10, 0);

    const int init_in = static_cast<int>(lroundf(init_st.input_gain_db * 2.0f));
    const int init_thr = static_cast<int>(lroundf(init_st.gate_threshold_db * 2.0f));
    const int init_bass = static_cast<int>(lroundf(init_st.eq_bass * 10.0f));
    const int init_mid = static_cast<int>(lroundf(init_st.eq_mid * 10.0f));
    const int init_treble = static_cast<int>(lroundf(init_st.eq_treble * 10.0f));
    const int init_out = static_cast<int>(lroundf(init_st.output_trim_db * 2.0f));

    build_rotary_knob(well, -320, "Input", -40, 40, 0, init_in, 5, false, apply_input_tenths, &s_input_knob);
    build_rotary_knob(well, -192, "Threshold", -160, -40, -120, init_thr, 5, false, apply_thresh_tenths,
                      &s_thresh_knob);
    build_rotary_knob(well, -64, "Bass", 0, 100, 50, init_bass, 1, true, apply_bass_tenths, &s_bass_knob);
    build_rotary_knob(well, 64, "Middle", 0, 100, 50, init_mid, 1, true, apply_mid_tenths, &s_mid_knob);
    build_rotary_knob(well, 192, "Treble", 0, 100, 50, init_treble, 1, true, apply_treble_tenths, &s_treble_knob);
    build_rotary_knob(well, 320, "Output", -40, 40, 0, init_out, 5, false, apply_output_tenths, &s_output_knob);

    /* Switch row below knobs: Noise Gate switch + EQ switch + Active/Bypass toggle */
    lv_obj_t *gate_box = lv_obj_create(well);
    lv_obj_set_size(gate_box, 250, 46);
    lv_obj_align(gate_box, LV_ALIGN_TOP_MID, -256, 178);
    lv_obj_set_scrollable(gate_box, false);
    lv_obj_set_style_bg_color(gate_box, lv_color_hex(0x171C26), 0);
    lv_obj_set_style_bg_opa(gate_box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(gate_box, lv_color_hex(0x283142), 0);
    lv_obj_set_style_border_width(gate_box, 1, 0);
    lv_obj_set_style_radius(gate_box, 12, 0);
    lv_obj_set_style_pad_hor(gate_box, 14, 0);
    lv_obj_set_flex_flow(gate_box, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(gate_box, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *gate_lbl = lv_label_create(gate_box);
    lv_label_set_text(gate_lbl, "Noise Gate");
    lv_obj_set_style_text_font(gate_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(gate_lbl, lv_color_hex(0xD8E2F0), 0);

    s_gate_state_lbl = lv_label_create(gate_box);
    lv_label_set_text(s_gate_state_lbl, "OPEN");
    lv_obj_set_style_text_font(s_gate_state_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_gate_state_lbl, lv_color_hex(0x48D597), 0);

    s_gate_switch = lv_switch_create(gate_box);
    lv_obj_set_size(s_gate_switch, 54, 28);
    lv_obj_set_style_bg_color(s_gate_switch, lv_color_hex(0x252D3D), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_gate_switch, lv_color_hex(0x2EA8FF),
                              static_cast<lv_style_selector_t>(LV_PART_INDICATOR) |
                                  static_cast<lv_style_selector_t>(LV_STATE_CHECKED));
    lv_obj_set_checked(s_gate_switch, init_st.gate_enabled != 0);
    s_last_gate_en = init_st.gate_enabled;
    lv_obj_add_event_cb(s_gate_switch, on_gate_switch_changed, LV_EVENT_VALUE_CHANGED, nullptr);

    lv_obj_t *eq_box = lv_obj_create(well);
    lv_obj_set_size(eq_box, 220, 46);
    lv_obj_align(eq_box, LV_ALIGN_TOP_MID, -6, 178);
    lv_obj_set_scrollable(eq_box, false);
    lv_obj_set_style_bg_color(eq_box, lv_color_hex(0x171C26), 0);
    lv_obj_set_style_bg_opa(eq_box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(eq_box, lv_color_hex(0x283142), 0);
    lv_obj_set_style_border_width(eq_box, 1, 0);
    lv_obj_set_style_radius(eq_box, 12, 0);
    lv_obj_set_style_pad_hor(eq_box, 14, 0);
    lv_obj_set_flex_flow(eq_box, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(eq_box, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *eq_lbl = lv_label_create(eq_box);
    lv_label_set_text(eq_lbl, "EQ");
    lv_obj_set_style_text_font(eq_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(eq_lbl, lv_color_hex(0xD8E2F0), 0);

    s_eq_state_lbl = lv_label_create(eq_box);
    lv_label_set_text(s_eq_state_lbl, init_st.eq_enabled ? "ON" : "OFF");
    lv_obj_set_style_text_font(s_eq_state_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_eq_state_lbl,
                                init_st.eq_enabled ? lv_color_hex(0x48D597) : lv_color_hex(0x6E7C94), 0);

    s_eq_switch = lv_switch_create(eq_box);
    lv_obj_set_size(s_eq_switch, 54, 28);
    lv_obj_set_style_bg_color(s_eq_switch, lv_color_hex(0x252D3D), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_eq_switch, lv_color_hex(0x2EA8FF),
                              static_cast<lv_style_selector_t>(LV_PART_INDICATOR) |
                                  static_cast<lv_style_selector_t>(LV_STATE_CHECKED));
    lv_obj_set_checked(s_eq_switch, init_st.eq_enabled != 0);
    s_last_eq_en = init_st.eq_enabled;
    lv_obj_add_event_cb(s_eq_switch, on_eq_switch_changed, LV_EVENT_VALUE_CHANGED, nullptr);

#ifndef CONFIG_ESP_NAM_NOISE_GATE
    disable_knob_widget(&s_thresh_knob);
    lv_obj_set_style_opa(gate_box, LV_OPA_40, 0);
    lv_label_set_text(s_gate_state_lbl, "N/A");
    lv_obj_set_style_text_color(s_gate_state_lbl, lv_color_hex(0x6E7C94), 0);
    lv_obj_add_state(s_gate_switch, LV_STATE_DISABLED);
    lv_obj_set_clickable(s_gate_switch, false);
#endif

#ifndef CONFIG_ESP_NAM_TONE_EQ
    disable_knob_widget(&s_bass_knob);
    disable_knob_widget(&s_mid_knob);
    disable_knob_widget(&s_treble_knob);
    lv_obj_set_style_opa(eq_box, LV_OPA_40, 0);
    lv_label_set_text(s_eq_state_lbl, "N/A");
    lv_obj_set_style_text_color(s_eq_state_lbl, lv_color_hex(0x6E7C94), 0);
    lv_obj_add_state(s_eq_switch, LV_STATE_DISABLED);
    lv_obj_set_clickable(s_eq_switch, false);
#endif

    s_bypass_btn = lv_button_create(well);
    lv_obj_set_size(s_bypass_btn, 250, 46);
    lv_obj_align(s_bypass_btn, LV_ALIGN_TOP_MID, 244, 178);
    lv_obj_set_style_bg_color(s_bypass_btn, lv_color_hex(0x232936), 0);
    lv_obj_set_style_bg_opa(s_bypass_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_bypass_btn, lv_color_hex(0x6E7C94), 0);
    lv_obj_set_style_border_width(s_bypass_btn, 2, 0);
    lv_obj_set_style_radius(s_bypass_btn, 12, 0);
    lv_obj_set_style_shadow_width(s_bypass_btn, 0, 0);
    lv_obj_add_event_cb(s_bypass_btn, on_bypass_clicked, LV_EVENT_CLICKED, nullptr);

    s_bypass_title = lv_label_create(s_bypass_btn);
    lv_label_set_text(s_bypass_title, "BYPASS: ON (DRY)");
    lv_obj_set_style_text_font(s_bypass_title, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_bypass_title, lv_color_hex(0xF2F6FA), 0);
    lv_obj_center(s_bypass_title);

    s_model_detail_label = lv_label_create(well);
    lv_label_set_text(s_model_detail_label, "Dry I2S Bypass  |  Tap folder or < > to load .nam / .wav");
    lv_obj_set_width(s_model_detail_label, 764);
    lv_label_set_long_mode(s_model_detail_label, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_align(s_model_detail_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_model_detail_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_model_detail_label, lv_color_hex(0x9BB2CC), 0);
    lv_obj_align(s_model_detail_label, LV_ALIGN_BOTTOM_MID, 0, -28);

    s_telemetry_label = lv_label_create(well);
    lv_label_set_text(s_telemetry_label, "Missed: 0  |  IO Err: 0  |  USB U/O: 0");
    lv_obj_set_style_text_font(s_telemetry_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_telemetry_label, lv_color_hex(0x7E899B), 0);
    lv_obj_align(s_telemetry_label, LV_ALIGN_BOTTOM_MID, 0, -4);

    build_nam_selector_bar(rack);
#ifdef CONFIG_ESP_NAM_CAB_IR
    build_ir_selector_bar(rack);
#endif
    build_nam_browser_modal(scr);
    build_settings_modal(scr);

    s_render_frame_cnt = 0;
    s_fps_window_start_us = esp_timer_get_time();
    s_current_fps = 0;
    s_fps_valid = false;
    s_fps_self_redraw = false;
    snprintf(s_last_fps_text, sizeof(s_last_fps_text), "%s", init_fps_txt);
    lv_display_add_event_cb(disp, on_disp_render_ready, LV_EVENT_RENDER_READY, nullptr);

    apply_bypass_visual(init_st.bypass);
    uac_audio_status_t init_uac = {};
    usb_audio_get_status(&init_uac);
    update_route_pills(init_st, init_uac);
    update_nam_bar_state(init_st);
#ifdef CONFIG_ESP_NAM_CAB_IR
    update_ir_bar_state(init_st);
#endif
    lv_timer_create(ui_timer_cb, 33, nullptr);

    esp_lv_adapter_unlock();
}
