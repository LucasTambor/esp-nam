#include "hmi/ui_core.h"

#include "bundle_gsp.h"
#include "esp_gsp_debug.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define UI_METER_SEGMENTS     24
#define UI_METER_MIN_DB       (-60.0f)
#define UI_METER_MAX_DB       0.0f
#define UI_METER_SEG_W        32
#define UI_METER_SEG_H        15
#define UI_METER_SEG_PITCH    20
#define UI_METER_PAD_X        6
#define UI_METER_PAD_Y        6
#define UI_DOUBLE_TAP_US      450000LL
#define UI_CAP_FULL_SWEEP_PX  150
#define UI_MARQUEE_VIEW_W     332
#define UI_MARQUEE_GAP_STR    "       "

enum {
    KNOB_INPUT = 0,
    KNOB_THRESH = 1,
    KNOB_BASS = 2,
    KNOB_MID = 3,
    KNOB_TREBLE = 4,
    KNOB_OUTPUT = 5,
};

enum {
    BAR_COLOR_IDLE = 0,
    BAR_COLOR_LOAD = 1,
    BAR_COLOR_LIVE = 2,
    BAR_COLOR_MUTE = 3,
    BAR_COLOR_ERR  = 4,
};

enum {
    ROUTE_MODE_I2S  = 0,
    ROUTE_MODE_USB  = 1,
    ROUTE_MODE_WARN = 2,
};

/* Exact ASCII (32..126) glyph advance widths for Montserrat-Medium.ttf @ 16 px. */
static const uint8_t kMontserrat16Adv[95] = {
    4, 4, 5, 11, 10, 13, 11, 2, 5, 5, 3, 8, 4, 5, 4, 5, 11, 5, 9, 9, 10, 9, 10, 8,
    10, 10, 4, 4, 9, 9, 9, 7, 16, 12, 12, 11, 13, 11, 10, 12, 13, 5, 8, 11, 10, 15,
    13, 13, 11, 13, 12, 10, 8, 11, 10, 16, 9, 9, 11, 5, 5, 5, 9, 10, 10, 10, 11, 9,
    11, 10, 5, 11, 11, 4, 5, 10, 4, 17, 11, 10, 11, 11, 6, 8, 6, 11, 8, 13, 8, 8,
    8, 6, 5, 6, 8
};

static inline uint16_t rgb888_to_rgb565(uint32_t rgb)
{
    const uint32_t r = (rgb >> 16) & 0xFFU;
    const uint32_t g = (rgb >> 8) & 0xFFU;
    const uint32_t b = rgb & 0xFFU;
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static int ascii_strcasecmp(const char *a, const char *b)
{
    if (a == NULL || b == NULL) {
        return (a == b) ? 0 : (a != NULL ? 1 : -1);
    }
    while (*a != '\0' && *b != '\0') {
        unsigned char ca = (unsigned char)*a++;
        unsigned char cb = (unsigned char)*b++;
        if (ca >= 'A' && ca <= 'Z') {
            ca = (unsigned char)(ca - 'A' + 'a');
        }
        if (cb >= 'A' && cb <= 'Z') {
            cb = (unsigned char)(cb - 'A' + 'a');
        }
        if (ca != cb) {
            return (int)ca - (int)cb;
        }
    }
    return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

static int measure_montserrat16_px(const char *s)
{
    if (s == NULL) {
        return 0;
    }
    int px = 0;
    for (const unsigned char *p = (const unsigned char *)s; *p != '\0'; ++p) {
        if (*p >= 32U && *p <= 126U) {
            px += (int)kMontserrat16Adv[*p - 32U];
        } else if ((*p & 0xC0U) != 0x80U) {
            px += 10;
        }
    }
    return px;
}

static inline float eq_dial_to_db_local(float dial_0_10)
{
    const float clamped = dial_0_10 < 0.0f ? 0.0f : (dial_0_10 > 10.0f ? 10.0f : dial_0_10);
    return (clamped - 5.0f) * 2.4f;
}

static inline uint32_t seg_on_rgb888(int idx)
{
    if (idx >= 22) {
        return 0xFF5A5AU;
    }
    if (idx >= 19) {
        return 0x5CC8FFU;
    }
    return 0x2EA8FFU;
}

static inline bool seg_pixel_inside(int lx, int sy)
{
    static const int kCorners[4][2] = {{2, 2}, {29, 2}, {2, 12}, {29, 12}};
    for (int i = 0; i < 4; ++i) {
        const int cx = kCorners[i][0];
        const int cy = kCorners[i][1];
        const bool in_x = (cx == 2) ? (lx < 3) : (lx > 28);
        const bool in_y = (cy == 2) ? (sy < 3) : (sy > 11);
        if (in_x && in_y) {
            const int dx = lx - cx;
            const int dy = sy - cy;
            if (dx * dx + dy * dy > 6) {
                return false;
            }
        }
    }
    return true;
}

/* --- Non-blocking framework callbacks (render-task context: Contract 1 & 3) --- */

static void draw_meter_canvas(const esp_gsp_canvas_surface_t *surface, void *user_ctx)
{
    const ui_meter_state_t *meter = (const ui_meter_state_t *)user_ctx;
    if (surface == NULL || surface->pixels == NULL || meter == NULL) {
        return;
    }

    const int lit = atomic_load_explicit(&meter->lit, memory_order_acquire);
    const uint32_t bg_rgb = 0x0D0F13U;
    const uint32_t off_rgb = 0x1A222EU;
    const uint16_t bg_565 = rgb888_to_rgb565(bg_rgb);
    const uint16_t off_565 = rgb888_to_rgb565(off_rgb);

    uint8_t *row_ptr = (uint8_t *)surface->pixels;
    for (uint16_t ry = 0; ry < surface->height; ++ry) {
        const int y = (int)surface->y + (int)ry;
        int seg_top_i = -1;
        int sy = 0;
        uint32_t seg_rgb = off_rgb;
        uint16_t seg_565 = off_565;

        if (y >= UI_METER_PAD_Y) {
            const int rel_y = y - UI_METER_PAD_Y;
            const int ti = rel_y / UI_METER_SEG_PITCH;
            const int rem = rel_y % UI_METER_SEG_PITCH;
            if (ti < UI_METER_SEGMENTS && rem < UI_METER_SEG_H) {
                seg_top_i = ti;
                sy = rem;
                const int idx = (UI_METER_SEGMENTS - 1) - ti;
                if (idx < lit) {
                    seg_rgb = seg_on_rgb888(idx);
                    seg_565 = rgb888_to_rgb565(seg_rgb);
                }
            }
        }

        if (surface->pixel_format == ESP_GSP_CANVAS_PIXEL_RGB565) {
            uint16_t *dst = (uint16_t *)row_ptr;
            for (uint16_t rx = 0; rx < surface->width; ++rx) {
                const int x = (int)surface->x + (int)rx;
                uint16_t px = bg_565;
                if (seg_top_i >= 0 && x >= UI_METER_PAD_X && x < (UI_METER_PAD_X + UI_METER_SEG_W)) {
                    if (seg_pixel_inside(x - UI_METER_PAD_X, sy)) {
                        px = seg_565;
                    }
                }
                dst[rx] = px;
            }
        } else {
            uint8_t *dst = row_ptr;
            for (uint16_t rx = 0; rx < surface->width; ++rx) {
                const int x = (int)surface->x + (int)rx;
                uint32_t px = bg_rgb;
                if (seg_top_i >= 0 && x >= UI_METER_PAD_X && x < (UI_METER_PAD_X + UI_METER_SEG_W)) {
                    if (seg_pixel_inside(x - UI_METER_PAD_X, sy)) {
                        px = seg_rgb;
                    }
                }
                dst[rx * 3U + 0U] = (uint8_t)((px >> 16) & 0xFFU);
                dst[rx * 3U + 1U] = (uint8_t)((px >> 8) & 0xFFU);
                dst[rx * 3U + 2U] = (uint8_t)(px & 0xFFU);
            }
        }
        row_ptr += surface->stride_bytes;
    }
}

static gsp_err_t bind_browser_row(esp_gsp_handle_t ui, esp_gsp_row_t row, uint32_t item_index, void *user_ctx)
{
    const ui_core_t *core = (const ui_core_t *)user_ctx;
    if (core == NULL) {
        return ESP_GSP_ERR_INVALID_ARG;
    }

    const int buf_idx = atomic_load_explicit(&core->active_cat_buf, memory_order_acquire);
    const ui_catalog_snapshot_t *snap = &core->cat_bufs[buf_idx & 1];
    if ((int)item_index >= snap->count) {
        return ESP_GSP_OK;
    }

    const bool active = ((int)item_index == snap->active_idx);
    const uint16_t border_565 = rgb888_to_rgb565(active ? 0x2EA8FFU : 0x252D3CU);
    const uint16_t bg_565 = rgb888_to_rgb565(active ? 0x163452U : 0x10141CU);
    const uint16_t fg_565 = rgb888_to_rgb565(active ? 0xFFFFFFU : 0xD8E2F0U);

    (void)gsp_main_browser_row_row_set_row_border_color(ui, row, border_565);
    (void)gsp_main_browser_row_row_set_row_bg_color(ui, row, bg_565);
    (void)gsp_main_browser_row_row_set_row_lbl_fg_color(ui, row, fg_565);
    return gsp_main_browser_row_row_set_row_lbl_text(ui, row, snap->rows[item_index]);
}

static inline void enqueue_cmd(ui_core_t *core, ui_cmd_t cmd)
{
    const unsigned int head = atomic_load_explicit(&core->cmd_head, memory_order_relaxed);
    const unsigned int tail = atomic_load_explicit(&core->cmd_tail, memory_order_acquire);
    if ((head - tail) >= UI_CMD_QUEUE_CAP) {
        return;
    }
    core->cmd_ring[head % UI_CMD_QUEUE_CAP] = cmd;
    atomic_store_explicit(&core->cmd_head, head + 1U, memory_order_release);
    if (core->backend != NULL && core->backend->wake_worker != NULL) {
        core->backend->wake_worker(core->backend->ctx);
    }
}

static void on_ui_event(esp_gsp_handle_t ui, const esp_gsp_event_t *event, void *user_ctx)
{
    (void)ui;
    ui_core_t *core = (ui_core_t *)user_ctx;
    if (core == NULL || event == NULL) {
        return;
    }

    gsp_main_call_event_t call = {0};
    if (!gsp_main_event_decode_call(event, &call)) {
        return;
    }
    if (call.action == GSP_MAIN_ACTION_CARD_NOOP) {
        return;
    }

    const ui_cmd_t cmd = {
        .kind = UI_CMD_GSP_ACTION,
        .action = (uint16_t)call.action,
        .arg = call.arg,
        .item = call.item,
    };
    enqueue_cmd(core, cmd);
}

static void on_pointer_sample(esp_gsp_handle_t ui, int32_t x, int32_t y, bool pressed, void *user_ctx)
{
    (void)ui;
    ui_core_t *core = (ui_core_t *)user_ctx;
    if (core == NULL) {
        return;
    }

    const bool was_pressed = atomic_load_explicit(&core->ptr_pressed, memory_order_relaxed);
    atomic_store_explicit(&core->ptr_x, (int)x, memory_order_relaxed);
    atomic_store_explicit(&core->ptr_y, (int)y, memory_order_relaxed);
    atomic_store_explicit(&core->ptr_pressed, pressed, memory_order_release);

    const int held = atomic_load_explicit(&core->cap_held_knob, memory_order_acquire);
    if (!pressed && was_pressed && held >= 0) {
        const ui_cmd_t rel_cmd = {
            .kind = UI_CMD_PTR_RELEASE,
            .action = 0U,
            .arg = 0U,
            .item = 0U,
        };
        enqueue_cmd(core, rel_cmd);
    } else if (pressed && held >= 0) {
        if (core->backend != NULL && core->backend->wake_worker != NULL) {
            core->backend->wake_worker(core->backend->ctx);
        }
    }
}

/* --- Application-worker helpers (worker context only: Contract 1 & 2) --- */

static void knob_compute_dot_pos(const ui_knob_state_t *kw, int step, int *out_x, int *out_y)
{
    const float span = (float)(kw->max_step - kw->min_step);
    const float norm = (span > 0.0f) ? ((float)(step - kw->min_step) / span) : 0.5f;
    const float deg = 225.0f + 270.0f * norm;
    const float rad = deg * (3.14159265358979323846f / 180.0f);
    *out_x = (int)lroundf(64.0f + 45.5f * sinf(rad) - 5.5f);
    *out_y = (int)lroundf(51.0f - 45.5f * cosf(rad) - 5.5f);
}

static void knob_set_arc_and_dot(ui_core_t *core, int idx, int step, bool update_arc)
{
    ui_knob_state_t *kw = &core->knobs[idx];
    esp_gsp_handle_t ui = core->ui;

    if (update_arc) {
        switch (idx) {
        case KNOB_INPUT:  (void)gsp_main_knob_in_arc_set_value(ui, step); break;
        case KNOB_THRESH: (void)gsp_main_knob_thr_arc_set_value(ui, step); break;
        case KNOB_BASS:   (void)gsp_main_knob_bass_arc_set_value(ui, step); break;
        case KNOB_MID:    (void)gsp_main_knob_mid_arc_set_value(ui, step); break;
        case KNOB_TREBLE: (void)gsp_main_knob_treb_arc_set_value(ui, step); break;
        case KNOB_OUTPUT: (void)gsp_main_knob_out_arc_set_value(ui, step); break;
        default: break;
        }
    }

    int dx = 0;
    int dy = 0;
    knob_compute_dot_pos(kw, step, &dx, &dy);
    if (dx != kw->last_dot_x || dy != kw->last_dot_y) {
        kw->last_dot_x = dx;
        kw->last_dot_y = dy;
        switch (idx) {
        case KNOB_INPUT:  (void)gsp_main_knob_in_dot_set_position(ui, dx, dy); break;
        case KNOB_THRESH: (void)gsp_main_knob_thr_dot_set_position(ui, dx, dy); break;
        case KNOB_BASS:   (void)gsp_main_knob_bass_dot_set_position(ui, dx, dy); break;
        case KNOB_MID:    (void)gsp_main_knob_mid_dot_set_position(ui, dx, dy); break;
        case KNOB_TREBLE: (void)gsp_main_knob_treb_dot_set_position(ui, dx, dy); break;
        case KNOB_OUTPUT: (void)gsp_main_knob_out_dot_set_position(ui, dx, dy); break;
        default: break;
        }
    }
}

static void knob_set_label_tenths(ui_core_t *core, int idx, int tenths)
{
    ui_knob_state_t *kw = &core->knobs[idx];
    const float val = (float)tenths * 0.1f;
    char buf[24];
    if (kw->is_dial) {
        snprintf(buf, sizeof(buf), "%.1f", (double)val);
    } else if (tenths > 0) {
        snprintf(buf, sizeof(buf), "+%.1f dB", (double)val);
    } else {
        snprintf(buf, sizeof(buf), "%.1f dB", (double)val);
    }

    switch (idx) {
    case KNOB_INPUT:  (void)gsp_main_knob_in_lbl_set_text(core->ui, buf); break;
    case KNOB_THRESH: (void)gsp_main_knob_thr_lbl_set_text(core->ui, buf); break;
    case KNOB_BASS:   (void)gsp_main_knob_bass_lbl_set_text(core->ui, buf); break;
    case KNOB_MID:    (void)gsp_main_knob_mid_lbl_set_text(core->ui, buf); break;
    case KNOB_TREBLE: (void)gsp_main_knob_treb_lbl_set_text(core->ui, buf); break;
    case KNOB_OUTPUT: (void)gsp_main_knob_out_lbl_set_text(core->ui, buf); break;
    default: break;
    }
}

static void push_eq_from_knobs(ui_core_t *core)
{
    if (core->backend == NULL || core->backend->set_eq == NULL) {
        return;
    }
    const float bass = (float)core->knobs[KNOB_BASS].last_tenths * 0.1f;
    const float mid = (float)core->knobs[KNOB_MID].last_tenths * 0.1f;
    const float treble = (float)core->knobs[KNOB_TREBLE].last_tenths * 0.1f;
    core->backend->set_eq(core->backend->ctx, core->eq_en, bass, mid, treble);
}

static void apply_knob_step(ui_core_t *core, int idx, int step, bool update_arc)
{
    ui_knob_state_t *kw = &core->knobs[idx];
    if (!kw->enabled) {
        return;
    }
    if (step < kw->min_step) {
        step = kw->min_step;
    } else if (step > kw->max_step) {
        step = kw->max_step;
    }
    kw->step = step;
    const int tenths = step * kw->step_tenths;
    kw->last_tenths = tenths;

    knob_set_arc_and_dot(core, idx, step, update_arc);
    knob_set_label_tenths(core, idx, tenths);

    const ui_backend_t *be = core->backend;
    if (be == NULL) {
        return;
    }
    const float val = (float)tenths * 0.1f;
    switch (idx) {
    case KNOB_INPUT:
        if (be->set_input_gain_db != NULL) {
            be->set_input_gain_db(be->ctx, val);
        }
        break;
    case KNOB_THRESH:
        if (be->set_gate != NULL) {
            be->set_gate(be->ctx, core->gate_en, val, core->gate_rel_ms);
        }
        break;
    case KNOB_BASS:
    case KNOB_MID:
    case KNOB_TREBLE:
        push_eq_from_knobs(core);
        break;
    case KNOB_OUTPUT:
        if (be->set_output_trim_db != NULL) {
            be->set_output_trim_db(be->ctx, val);
        }
        break;
    default:
        break;
    }
}

static void sync_knob_from_dsp(ui_core_t *core, int idx, float val)
{
    ui_knob_state_t *kw = &core->knobs[idx];
    if (!kw->enabled || kw->step_tenths <= 0 || core->cap_drag_knob == idx) {
        return;
    }
    const int tenths = (int)lroundf(val * 10.0f);
    if (tenths == kw->last_tenths) {
        return;
    }
    int step = tenths / kw->step_tenths;
    if (step < kw->min_step) {
        step = kw->min_step;
    } else if (step > kw->max_step) {
        step = kw->max_step;
    }
    kw->step = step;
    kw->last_tenths = tenths;
    knob_set_arc_and_dot(core, idx, step, true);
    knob_set_label_tenths(core, idx, tenths);
}

static void handle_knob_tap(ui_core_t *core, int idx)
{
    ui_knob_state_t *kw = &core->knobs[idx];
    if (!kw->enabled) {
        return;
    }
    if (core->suppress_knob_tap[idx]) {
        core->suppress_knob_tap[idx] = false;
        return;
    }
    const int64_t now_us = core->backend->now_us(core->backend->ctx);
    if (kw->last_tap_us != 0 && (now_us - kw->last_tap_us) <= UI_DOUBLE_TAP_US) {
        kw->last_tap_us = 0;
        apply_knob_step(core, idx, kw->default_step, true);
    } else {
        kw->last_tap_us = (now_us == 0) ? 1 : now_us;
    }
}

static void disable_knob_group(esp_gsp_handle_t ui, ui_knob_state_t *kw, int idx)
{
    kw->enabled = false;
    switch (idx) {
    case KNOB_THRESH:
        (void)gsp_main_knob_thr_cell_set_enabled(ui, false);
        (void)gsp_main_knob_thr_arc_set_enabled(ui, false);
        (void)gsp_main_knob_thr_cap_set_enabled(ui, false);
        (void)gsp_main_knob_thr_hit_set_enabled(ui, false);
        (void)gsp_main_knob_thr_lbl_set_text(ui, "N/A");
        break;
    case KNOB_BASS:
        (void)gsp_main_knob_bass_cell_set_enabled(ui, false);
        (void)gsp_main_knob_bass_arc_set_enabled(ui, false);
        (void)gsp_main_knob_bass_cap_set_enabled(ui, false);
        (void)gsp_main_knob_bass_hit_set_enabled(ui, false);
        (void)gsp_main_knob_bass_lbl_set_text(ui, "N/A");
        break;
    case KNOB_MID:
        (void)gsp_main_knob_mid_cell_set_enabled(ui, false);
        (void)gsp_main_knob_mid_arc_set_enabled(ui, false);
        (void)gsp_main_knob_mid_cap_set_enabled(ui, false);
        (void)gsp_main_knob_mid_hit_set_enabled(ui, false);
        (void)gsp_main_knob_mid_lbl_set_text(ui, "N/A");
        break;
    case KNOB_TREBLE:
        (void)gsp_main_knob_treb_cell_set_enabled(ui, false);
        (void)gsp_main_knob_treb_arc_set_enabled(ui, false);
        (void)gsp_main_knob_treb_cap_set_enabled(ui, false);
        (void)gsp_main_knob_treb_hit_set_enabled(ui, false);
        (void)gsp_main_knob_treb_lbl_set_text(ui, "N/A");
        break;
    default:
        break;
    }
}

static void update_meter_column(ui_core_t *core, ui_meter_state_t *m, bool is_out, float db)
{
    int lit = 0;
    if (db > UI_METER_MIN_DB) {
        const float norm = (db - UI_METER_MIN_DB) / (UI_METER_MAX_DB - UI_METER_MIN_DB);
        lit = (int)lroundf(norm * UI_METER_SEGMENTS);
        if (lit < 1) {
            lit = 1;
        } else if (lit > UI_METER_SEGMENTS) {
            lit = UI_METER_SEGMENTS;
        }
    }

    if (lit != m->last_lit) {
        const int prev = m->last_lit;
        m->last_lit = lit;
        atomic_store_explicit(&m->lit, lit, memory_order_release);

        if (prev < 0) {
            if (is_out) {
                (void)gsp_main_out_meter_canvas_invalidate(core->ui);
            } else {
                (void)gsp_main_in_meter_canvas_invalidate(core->ui);
            }
        } else {
            const int lo_idx = (lit < prev) ? lit : prev;
            const int hi_idx = ((lit > prev) ? lit : prev) - 1;
            if (hi_idx >= lo_idx) {
                const int top_first = (UI_METER_SEGMENTS - 1) - hi_idx;
                const int top_last = (UI_METER_SEGMENTS - 1) - lo_idx;
                const gsp_rect_t dirty = {
                    .x1 = UI_METER_PAD_X,
                    .y1 = (int16_t)(UI_METER_PAD_Y + top_first * UI_METER_SEG_PITCH),
                    .x2 = UI_METER_PAD_X + UI_METER_SEG_W,
                    .y2 = (int16_t)(UI_METER_PAD_Y + top_last * UI_METER_SEG_PITCH + UI_METER_SEG_H),
                };
                if (is_out) {
                    (void)gsp_main_out_meter_canvas_invalidate_dirty(core->ui, dirty);
                } else {
                    (void)gsp_main_in_meter_canvas_invalidate_dirty(core->ui, dirty);
                }
            }
        }
    }

    const int tenths = (db <= -90.0f) ? -1000 : (int)lroundf(db * 10.0f);
    if (tenths != m->last_db_tenths && (tenths == -1000 || abs(tenths - m->last_db_tenths) >= 5)) {
        char buf[16];
        if (tenths == -1000) {
            snprintf(buf, sizeof(buf), "-inf");
        } else {
            snprintf(buf, sizeof(buf), "%.1f", (double)db);
        }
        if (is_out) {
            (void)gsp_main_out_db_lbl_set_text(core->ui, buf);
        } else {
            (void)gsp_main_in_db_lbl_set_text(core->ui, buf);
        }
        m->last_db_tenths = tenths;
    }
}

static void apply_bypass_visual(ui_core_t *core, int bypass)
{
    if (bypass == core->last_bypass) {
        return;
    }
    core->last_bypass = bypass;
    if (bypass != 0) {
        (void)gsp_main_bypass_btn_set_color_rgb888(core->ui, 0x232936U);
        (void)gsp_main_theme_set_bypass_border_rgb888(core->ui, 0x6E7C94U);
        (void)gsp_main_bypass_lbl_set_text(core->ui, "BYPASS: ON (DRY)");
    } else {
        (void)gsp_main_bypass_btn_set_color_rgb888(core->ui, 0x163452U);
        (void)gsp_main_theme_set_bypass_border_rgb888(core->ui, 0x2EA8FFU);
        (void)gsp_main_bypass_lbl_set_text(core->ui, "ACTIVE CHAIN");
    }
}

static void update_eq_state_badge(ui_core_t *core, int enabled)
{
    (void)gsp_main_eq_lbl_on_set_visible(core->ui, enabled != 0);
    (void)gsp_main_eq_lbl_off_set_visible(core->ui, enabled == 0);
}

static void update_gate_state_badge(ui_core_t *core, int gate_vis)
{
    if (gate_vis == core->last_gate_vis) {
        return;
    }
    core->last_gate_vis = gate_vis;
    (void)gsp_main_gate_lbl_open_set_visible(core->ui, gate_vis == 2);
    (void)gsp_main_gate_lbl_muted_set_visible(core->ui, gate_vis == 1);
    (void)gsp_main_gate_lbl_off_set_visible(core->ui, gate_vis == 0);
}

static double compute_active_latency_ms(const ui_core_t *core, const ui_dsp_stats_t *st, const ui_uac_status_t *uac)
{
    const double sr = (core->backend->caps.sample_rate_hz > 0U) ? (double)core->backend->caps.sample_rate_hz : 48000.0;
    const double frames = (core->backend->caps.block_frames > 0U) ? (double)core->backend->caps.block_frames : 64.0;
    const double block_ms = (1000.0 * frames) / sr;
    const bool in_i2s = st->i2s_available != 0 && st->in_route_active == UI_ROUTE_I2S;
    const bool out_i2s = st->i2s_available != 0 && st->out_route_active == UI_ROUTE_I2S;
    const bool using_i2s = in_i2s || out_i2s;
    const double half_codec_ms = 0.30;
    const double usb_urb_ms = 2.00;
    const double in_lat_ms = in_i2s ? (block_ms + half_codec_ms)
                                    : (usb_urb_ms + (1000.0 * (double)uac->rx.ring_fill_frames) / sr);
    const double out_lat_ms = out_i2s ? (block_ms + half_codec_ms)
                                      : ((1000.0 * (double)uac->tx.ring_fill_frames) / sr + 3.0 * usb_urb_ms);
    return in_lat_ms + out_lat_ms + (using_i2s ? 0.0 : block_ms);
}

static void apply_route_pill_text(esp_gsp_handle_t ui, bool is_out, int mode, int prev_mode, const char *txt)
{
    if (mode != prev_mode) {
        if (is_out) {
            (void)gsp_main_out_route_i2s_wrap_set_visible(ui, mode == ROUTE_MODE_I2S);
            (void)gsp_main_out_route_lbl_usb_set_visible(ui, mode == ROUTE_MODE_USB);
            (void)gsp_main_out_route_lbl_warn_set_visible(ui, mode == ROUTE_MODE_WARN);
        } else {
            (void)gsp_main_in_route_i2s_wrap_set_visible(ui, mode == ROUTE_MODE_I2S);
            (void)gsp_main_in_route_lbl_usb_set_visible(ui, mode == ROUTE_MODE_USB);
            (void)gsp_main_in_route_lbl_warn_set_visible(ui, mode == ROUTE_MODE_WARN);
        }
    }
    if (is_out) {
        if (mode == ROUTE_MODE_I2S) {
            (void)gsp_main_out_route_lbl_i2s_set_text(ui, txt);
        } else if (mode == ROUTE_MODE_USB) {
            (void)gsp_main_out_route_lbl_usb_set_text(ui, txt);
        } else {
            (void)gsp_main_out_route_lbl_warn_set_text(ui, txt);
        }
    } else {
        if (mode == ROUTE_MODE_I2S) {
            (void)gsp_main_in_route_lbl_i2s_set_text(ui, txt);
        } else if (mode == ROUTE_MODE_USB) {
            (void)gsp_main_in_route_lbl_usb_set_text(ui, txt);
        } else {
            (void)gsp_main_in_route_lbl_warn_set_text(ui, txt);
        }
    }
}

static void update_route_pills(ui_core_t *core, const ui_dsp_stats_t *st, const ui_uac_status_t *uac)
{
    const ui_capabilities_t *caps = &core->backend->caps;
    if (!caps->has_codec && !caps->has_usb_audio) {
        if (strcmp("IN: TMR", core->last_in_route_text) != 0) {
            snprintf(core->last_in_route_text, sizeof(core->last_in_route_text), "IN: TMR");
            apply_route_pill_text(core->ui, false, ROUTE_MODE_I2S, core->last_in_route_mode, "IN: TMR");
            core->last_in_route_mode = ROUTE_MODE_I2S;
        }
        if (strcmp("OUT: TMR", core->last_out_route_text) != 0) {
            snprintf(core->last_out_route_text, sizeof(core->last_out_route_text), "OUT: TMR");
            apply_route_pill_text(core->ui, true, ROUTE_MODE_I2S, core->last_out_route_mode, "OUT: TMR");
            core->last_out_route_mode = ROUTE_MODE_I2S;
        }
        if (strcmp("48k | 1.33 ms", core->last_rate_text) != 0) {
            snprintf(core->last_rate_text, sizeof(core->last_rate_text), "48k | 1.33 ms");
            (void)gsp_main_rate_lbl_set_text(core->ui, "48k | 1.33 ms");
        }
        return;
    }

    char in_txt[32];
    uint32_t in_border = 0x2EA8FFU;
    uint32_t in_bg = 0x101318U;
    int in_mode = ROUTE_MODE_I2S;
    if (st->in_route_active == UI_ROUTE_I2S) {
        if (st->i2s_available != 0) {
            snprintf(in_txt, sizeof(in_txt), "IN: I2S");
        } else {
            snprintf(in_txt, sizeof(in_txt), "IN: I2S --");
            in_border = 0xE6A23CU;
            in_bg = 0x241D14U;
            in_mode = ROUTE_MODE_WARN;
        }
    } else if (uac->rx.streaming) {
        if (uac->rx.channels >= 2U) {
            snprintf(in_txt, sizeof(in_txt), "IN: USB C%d", st->usb_in_ch);
        } else {
            snprintf(in_txt, sizeof(in_txt), "IN: USB");
        }
        in_border = 0x48D597U;
        in_bg = 0x122620U;
        in_mode = ROUTE_MODE_USB;
    } else {
        snprintf(in_txt, sizeof(in_txt), "IN: USB --");
        in_border = 0xE6A23CU;
        in_bg = 0x241D14U;
        in_mode = ROUTE_MODE_WARN;
    }

    if (in_mode != core->last_in_route_mode || strcmp(in_txt, core->last_in_route_text) != 0) {
        snprintf(core->last_in_route_text, sizeof(core->last_in_route_text), "%s", in_txt);
        apply_route_pill_text(core->ui, false, in_mode, core->last_in_route_mode, in_txt);
        core->last_in_route_mode = in_mode;
    }
    if (in_border != core->last_in_route_border) {
        core->last_in_route_border = in_border;
        (void)gsp_main_theme_set_in_route_border_rgb888(core->ui, in_border);
    }
    if (in_bg != core->last_in_route_bg) {
        core->last_in_route_bg = in_bg;
        (void)gsp_main_in_route_btn_set_color_rgb888(core->ui, in_bg);
    }

    char out_txt[32];
    uint32_t out_border = 0x2EA8FFU;
    uint32_t out_bg = 0x101318U;
    int out_mode = ROUTE_MODE_I2S;
    if (st->out_route_active == UI_ROUTE_I2S) {
        if (st->i2s_available != 0) {
            snprintf(out_txt, sizeof(out_txt), "OUT: I2S");
        } else {
            snprintf(out_txt, sizeof(out_txt), "OUT: I2S --");
            out_border = 0xE6A23CU;
            out_bg = 0x241D14U;
            out_mode = ROUTE_MODE_WARN;
        }
    } else if (uac->tx.streaming) {
        snprintf(out_txt, sizeof(out_txt), "OUT: USB");
        out_border = 0x48D597U;
        out_bg = 0x122620U;
        out_mode = ROUTE_MODE_USB;
    } else {
        snprintf(out_txt, sizeof(out_txt), "OUT: USB --");
        out_border = 0xE6A23CU;
        out_bg = 0x241D14U;
        out_mode = ROUTE_MODE_WARN;
    }

    if (out_mode != core->last_out_route_mode || strcmp(out_txt, core->last_out_route_text) != 0) {
        snprintf(core->last_out_route_text, sizeof(core->last_out_route_text), "%s", out_txt);
        apply_route_pill_text(core->ui, true, out_mode, core->last_out_route_mode, out_txt);
        core->last_out_route_mode = out_mode;
    }
    if (out_border != core->last_out_route_border) {
        core->last_out_route_border = out_border;
        (void)gsp_main_theme_set_out_route_border_rgb888(core->ui, out_border);
    }
    if (out_bg != core->last_out_route_bg) {
        core->last_out_route_bg = out_bg;
        (void)gsp_main_out_route_btn_set_color_rgb888(core->ui, out_bg);
    }

    char rate_txt[32];
    const bool in_ready = (st->in_route_active == UI_ROUTE_I2S && st->i2s_available != 0) || uac->rx.streaming;
    const bool out_ready = (st->out_route_active == UI_ROUTE_I2S && st->i2s_available != 0) || uac->tx.streaming;
    if (!in_ready || !out_ready) {
        snprintf(rate_txt, sizeof(rate_txt), "48k | %s --",
                 (st->in_route_active == UI_ROUTE_USB || st->out_route_active == UI_ROUTE_USB) ? "USB" : "I2S");
    } else if (st->in_route_active == UI_ROUTE_I2S && st->out_route_active == UI_ROUTE_I2S) {
        snprintf(rate_txt, sizeof(rate_txt), "48k | 3.27 ms");
    } else {
        snprintf(rate_txt, sizeof(rate_txt), "48k | %.1f ms", compute_active_latency_ms(core, st, uac));
    }
    if (strcmp(rate_txt, core->last_rate_text) != 0) {
        snprintf(core->last_rate_text, sizeof(core->last_rate_text), "%s", rate_txt);
        (void)gsp_main_rate_lbl_set_text(core->ui, rate_txt);
    }

    if (caps->has_usb_audio && st->usb_in_ch != core->last_usb_ch) {
        core->last_usb_ch = st->usb_in_ch;
        char ch_buf[24];
        snprintf(ch_buf, sizeof(ch_buf), "USB In: Ch %d", st->usb_in_ch);
        (void)gsp_main_usb_ch_lbl_set_text(core->ui, ch_buf);
    }
}

static void set_bar_slot_visibility(esp_gsp_handle_t ui, bool is_ir, int slot)
{
    if (is_ir) {
        (void)gsp_main_ir_idle_wrap_set_visible(ui, slot == BAR_COLOR_IDLE);
        (void)gsp_main_ir_lbl_load_set_visible(ui, slot == BAR_COLOR_LOAD);
        (void)gsp_main_ir_lbl_live_set_visible(ui, slot == BAR_COLOR_LIVE);
        (void)gsp_main_ir_lbl_mute_set_visible(ui, slot == BAR_COLOR_MUTE);
        (void)gsp_main_ir_lbl_err_set_visible(ui, slot == BAR_COLOR_ERR);
    } else {
        (void)gsp_main_nam_idle_wrap_set_visible(ui, slot == BAR_COLOR_IDLE);
        (void)gsp_main_nam_lbl_load_set_visible(ui, slot == BAR_COLOR_LOAD);
        (void)gsp_main_nam_lbl_live_set_visible(ui, slot == BAR_COLOR_LIVE);
        (void)gsp_main_nam_lbl_mute_set_visible(ui, slot == BAR_COLOR_MUTE);
        (void)gsp_main_nam_lbl_err_set_visible(ui, slot == BAR_COLOR_ERR);
    }
}

static void set_bar_slot_text_and_x(esp_gsp_handle_t ui, bool is_ir, int slot, const char *txt, int x)
{
    if (is_ir) {
        switch (slot) {
        case BAR_COLOR_IDLE:
            if (txt != NULL) (void)gsp_main_ir_lbl_idle_set_text(ui, txt);
            (void)gsp_main_ir_lbl_idle_set_x(ui, x);
            break;
        case BAR_COLOR_LOAD:
            if (txt != NULL) (void)gsp_main_ir_lbl_load_set_text(ui, txt);
            (void)gsp_main_ir_lbl_load_set_x(ui, x);
            break;
        case BAR_COLOR_LIVE:
            if (txt != NULL) (void)gsp_main_ir_lbl_live_set_text(ui, txt);
            (void)gsp_main_ir_lbl_live_set_x(ui, x);
            break;
        case BAR_COLOR_MUTE:
            if (txt != NULL) (void)gsp_main_ir_lbl_mute_set_text(ui, txt);
            (void)gsp_main_ir_lbl_mute_set_x(ui, x);
            break;
        case BAR_COLOR_ERR:
            if (txt != NULL) (void)gsp_main_ir_lbl_err_set_text(ui, txt);
            (void)gsp_main_ir_lbl_err_set_x(ui, x);
            break;
        default: break;
        }
    } else {
        switch (slot) {
        case BAR_COLOR_IDLE:
            if (txt != NULL) (void)gsp_main_nam_lbl_idle_set_text(ui, txt);
            (void)gsp_main_nam_lbl_idle_set_x(ui, x);
            break;
        case BAR_COLOR_LOAD:
            if (txt != NULL) (void)gsp_main_nam_lbl_load_set_text(ui, txt);
            (void)gsp_main_nam_lbl_load_set_x(ui, x);
            break;
        case BAR_COLOR_LIVE:
            if (txt != NULL) (void)gsp_main_nam_lbl_live_set_text(ui, txt);
            (void)gsp_main_nam_lbl_live_set_x(ui, x);
            break;
        case BAR_COLOR_MUTE:
            if (txt != NULL) (void)gsp_main_nam_lbl_mute_set_text(ui, txt);
            (void)gsp_main_nam_lbl_mute_set_x(ui, x);
            break;
        case BAR_COLOR_ERR:
            if (txt != NULL) (void)gsp_main_nam_lbl_err_set_text(ui, txt);
            (void)gsp_main_nam_lbl_err_set_x(ui, x);
            break;
        default: break;
        }
    }
}

static void apply_bar_marquee_text(ui_core_t *core, bool is_ir, int slot, const char *raw_name)
{
    char *last_raw = is_ir ? core->last_ir_raw : core->last_nam_raw;
    char *last_marquee = is_ir ? core->last_ir_marquee : core->last_nam_marquee;
    int *last_slot = is_ir ? &core->last_ir_color_slot : &core->last_nam_color_slot;
    int *text_px = is_ir ? &core->ir_text_px : &core->nam_text_px;
    int *period_px = is_ir ? &core->ir_period_px : &core->nam_period_px;
    int *marquee_x = is_ir ? &core->ir_marquee_x : &core->nam_marquee_x;

    const bool slot_changed = (slot != *last_slot);
    const bool text_changed = (strcmp(raw_name, last_raw) != 0);
    if (!slot_changed && !text_changed) {
        return;
    }

    snprintf(last_raw, 192U, "%s", raw_name);
    *text_px = measure_montserrat16_px(raw_name);
    if (*text_px > UI_MARQUEE_VIEW_W) {
        const int gap_px = measure_montserrat16_px(UI_MARQUEE_GAP_STR);
        *period_px = *text_px + gap_px;
        snprintf(last_marquee, 400U, "%s%s%s", raw_name, UI_MARQUEE_GAP_STR, raw_name);
    } else {
        *period_px = 0;
        snprintf(last_marquee, 400U, "%s", raw_name);
    }
    *marquee_x = 0;

    if (slot_changed) {
        *last_slot = slot;
        set_bar_slot_visibility(core->ui, is_ir, slot);
    }
    set_bar_slot_text_and_x(core->ui, is_ir, slot, last_marquee, 0);
}

static void step_circular_marquees(ui_core_t *core)
{
    if (core->nam_period_px > 0) {
        core->nam_marquee_x -= 2;
        if (core->nam_marquee_x <= -core->nam_period_px) {
            core->nam_marquee_x += core->nam_period_px;
        }
        set_bar_slot_text_and_x(core->ui, false, core->last_nam_color_slot, NULL, core->nam_marquee_x);
    }
    if (core->backend->caps.has_cab_ir && core->ir_period_px > 0) {
        core->ir_marquee_x -= 2;
        if (core->ir_marquee_x <= -core->ir_period_px) {
            core->ir_marquee_x += core->ir_period_px;
        }
        set_bar_slot_text_and_x(core->ui, true, core->last_ir_color_slot, NULL, core->ir_marquee_x);
    }
}

static void update_nam_bar_state(ui_core_t *core, const ui_dsp_stats_t *st, const ui_model_info_t *info,
                                 const ui_ir_info_t *ir_info)
{
    const double proc_ms =
        (st->cycles_mean == 0U || st->cpu_hz == 0U) ? 0.0 : ((double)st->cycles_mean * 1000.0) / (double)st->cpu_hz;

    char name_buf[192];
    char detail_buf[224];
    char arch_buf[32];
    char loud_buf[32];
    uint32_t border_hex = 0x262F3FU;
    uint32_t meta_border_hex = 0x262F3FU;
    int color_slot = BAR_COLOR_IDLE;

    char ir_tag[64];
    if (core->backend->caps.has_cab_ir) {
        if (ir_info->loaded) {
            snprintf(ir_tag, sizeof(ir_tag), "Cab IR: %s", st->ir_enabled ? "ON" : "MUTED");
        } else {
            snprintf(ir_tag, sizeof(ir_tag), "Cab IR: OFF");
        }
    } else {
        snprintf(ir_tag, sizeof(ir_tag), "Cab IR: N/A");
    }

    if (info->loading) {
        const char *stg = info->loading_stage[0] != '\0' ? info->loading_stage : "Loading model...";
        snprintf(name_buf, sizeof(name_buf), "%s", stg);
        snprintf(detail_buf, sizeof(detail_buf), "%s  (%s)", stg, info->pending_name);
        snprintf(arch_buf, sizeof(arch_buf), "LOAD %d%%", info->loading_pct);
        snprintf(loud_buf, sizeof(loud_buf), "WAIT");
        border_hex = 0x5CC8FFU;
        color_slot = BAR_COLOR_LOAD;
    } else if (info->loaded) {
        snprintf(name_buf, sizeof(name_buf), "%s", info->name);
        const char *rt_state = "BYPASS";
        if (st->bypass == 0) {
            rt_state = (st->output_nam != 0) ? "LIVE RISCV PIE" : "OVER BUDGET (DRY)";
        }
        const char *cache_lbl =
            info->from_p4cache ? (info->channels == 3 ? "(.lite.p4cache)" : "(.p4cache)") : "(cal)";
        snprintf(detail_buf, sizeof(detail_buf), "%s  |  %dch %s  |  %s  |  %.2f / 1.33 ms  |  Out %+.1f dB",
                 rt_state, info->channels, cache_lbl, ir_tag, proc_ms, (double)st->output_gain_db);
        if (info->is_slimmable) {
            if (info->channels == 3) {
                snprintf(arch_buf, sizeof(arch_buf), "PIE 3ch LITE");
                snprintf(loud_buf, sizeof(loud_buf), "TAP 8ch FULL");
            } else {
                snprintf(arch_buf, sizeof(arch_buf), "PIE 8ch FULL");
                snprintf(loud_buf, sizeof(loud_buf), "TAP 3ch LITE");
            }
            meta_border_hex = 0x2EA8FFU;
        } else {
            snprintf(arch_buf, sizeof(arch_buf), "PIE %dch", info->channels);
            snprintf(loud_buf, sizeof(loud_buf), "RMS %.4f", (double)info->rms_error);
        }
        border_hex = (st->bypass == 0 && st->output_nam == 0 && st->nam_blocks > 0U) ? 0xE6A23CU : 0x2EA8FFU;
        color_slot = BAR_COLOR_LIVE;
    } else if (info->has_error) {
        snprintf(name_buf, sizeof(name_buf), "Error: %s", info->error_msg);
        snprintf(detail_buf, sizeof(detail_buf), "Model rejected: %s", info->error_msg);
        snprintf(arch_buf, sizeof(arch_buf), "ERROR");
        snprintf(loud_buf, sizeof(loud_buf), "--");
        border_hex = 0xE05252U;
        color_slot = BAR_COLOR_ERR;
    } else {
        snprintf(name_buf, sizeof(name_buf), "Select NAM Model...");
        const char *in_tag = st->in_route_active == UI_ROUTE_USB ? "USB" : "I2S";
        const char *out_tag = st->out_route_active == UI_ROUTE_USB ? "USB" : "I2S";
        char dry_tag[40];
        if (st->bypass != 0) {
            snprintf(dry_tag, sizeof(dry_tag), "Dry %s->%s Bypass", in_tag, out_tag);
        } else {
            snprintf(dry_tag, sizeof(dry_tag), "Active %s->%s (no amp)", in_tag, out_tag);
        }
        snprintf(detail_buf, sizeof(detail_buf), "%s  |  %s  |  Tap folder or < > to load .nam / .wav",
                 dry_tag, ir_tag);
        snprintf(arch_buf, sizeof(arch_buf), "NO MODEL");
        snprintf(loud_buf, sizeof(loud_buf), "BYPASS");
        color_slot = BAR_COLOR_IDLE;
    }

    apply_bar_marquee_text(core, false, color_slot, name_buf);

    if (border_hex != core->last_nam_border) {
        core->last_nam_border = border_hex;
        (void)gsp_main_theme_set_nam_field_border_rgb888(core->ui, border_hex);
    }
    if (meta_border_hex != core->last_nam_meta_border) {
        core->last_nam_meta_border = meta_border_hex;
        (void)gsp_main_theme_set_nam_meta_border_rgb888(core->ui, meta_border_hex);
    }
    if (strcmp(detail_buf, core->last_detail_text) != 0) {
        snprintf(core->last_detail_text, sizeof(core->last_detail_text), "%s", detail_buf);
        (void)gsp_main_model_detail_lbl_set_text(core->ui, detail_buf);
    }
    if (strcmp(arch_buf, core->last_nam_arch) != 0) {
        snprintf(core->last_nam_arch, sizeof(core->last_nam_arch), "%s", arch_buf);
        (void)gsp_main_nam_arch_lbl_set_text(core->ui, arch_buf);
    }
    if (strcmp(loud_buf, core->last_nam_loud) != 0) {
        snprintf(core->last_nam_loud, sizeof(core->last_nam_loud), "%s", loud_buf);
        (void)gsp_main_nam_loud_lbl_set_text(core->ui, loud_buf);
    }
}

static void update_ir_bar_state(ui_core_t *core, const ui_dsp_stats_t *st, const ui_ir_info_t *info)
{
    if (!core->backend->caps.has_cab_ir) {
        return;
    }

    char name_buf[192];
    char top_buf[32];
    char sub_buf[32];
    uint32_t border_hex = 0x262F3FU;
    uint32_t meta_border_hex = 0x262F3FU;
    int color_slot = BAR_COLOR_IDLE;

    if (info->loading) {
        snprintf(name_buf, sizeof(name_buf), "Loading IR: %s...", info->pending_name);
        snprintf(top_buf, sizeof(top_buf), "LOADING");
        snprintf(sub_buf, sizeof(sub_buf), "WAIT");
        border_hex = 0x5CC8FFU;
        color_slot = BAR_COLOR_LOAD;
    } else if (info->loaded) {
        snprintf(name_buf, sizeof(name_buf), "%s", info->name);
        snprintf(top_buf, sizeof(top_buf), "%lu TAPS", (unsigned long)info->active_taps);
        if (st->ir_enabled != 0) {
            if (info->resampled) {
                snprintf(sub_buf, sizeof(sub_buf), "%.0fk->48k", info->wav_sample_rate_hz / 1000.0);
            } else {
                snprintf(sub_buf, sizeof(sub_buf), "IR ON");
            }
            border_hex = 0x2EA8FFU;
            meta_border_hex = 0x2EA8FFU;
            color_slot = BAR_COLOR_LIVE;
        } else {
            snprintf(sub_buf, sizeof(sub_buf), "IR MUTED");
            border_hex = 0x6E7C94U;
            meta_border_hex = 0xE6A23CU;
            color_slot = BAR_COLOR_MUTE;
        }
    } else if (info->has_error) {
        snprintf(name_buf, sizeof(name_buf), "Error: %s", info->error_msg);
        snprintf(top_buf, sizeof(top_buf), "IR ERR");
        snprintf(sub_buf, sizeof(sub_buf), "--");
        border_hex = 0xE05252U;
        color_slot = BAR_COLOR_ERR;
    } else {
        snprintf(name_buf, sizeof(name_buf), "Select IR...");
        snprintf(top_buf, sizeof(top_buf), "NO CAB IR");
        snprintf(sub_buf, sizeof(sub_buf), "FLAT");
        color_slot = BAR_COLOR_IDLE;
    }

    apply_bar_marquee_text(core, true, color_slot, name_buf);

    if (border_hex != core->last_ir_border) {
        core->last_ir_border = border_hex;
        (void)gsp_main_theme_set_ir_field_border_rgb888(core->ui, border_hex);
    }
    if (meta_border_hex != core->last_ir_meta_border) {
        core->last_ir_meta_border = meta_border_hex;
        (void)gsp_main_theme_set_ir_meta_border_rgb888(core->ui, meta_border_hex);
    }
    if (strcmp(top_buf, core->last_ir_top) != 0) {
        snprintf(core->last_ir_top, sizeof(core->last_ir_top), "%s", top_buf);
        (void)gsp_main_ir_top_lbl_set_text(core->ui, top_buf);
    }
    if (strcmp(sub_buf, core->last_ir_sub) != 0) {
        snprintf(core->last_ir_sub, sizeof(core->last_ir_sub), "%s", sub_buf);
        (void)gsp_main_ir_sub_lbl_set_text(core->ui, sub_buf);
    }
}

static void populate_browser_modal(ui_core_t *core)
{
    const ui_backend_t *be = core->backend;
    const bool is_nam = !core->browser_is_ir;

    (void)gsp_main_modal_hdr_lbl_set_text(
        core->ui, is_nam ? "Select NAM Model (/sdcard)" : "Select Cabinet IR (/sdcard/*.wav)");

    uint32_t cat_gen = 0U;
    const int file_count = is_nam
                               ? be->get_model_files(be->ctx, core->raw_files, UI_BACKEND_MAX_FILES, &cat_gen)
                               : be->get_ir_files(be->ctx, core->raw_files, UI_BACKEND_MAX_FILES, &cat_gen);
    core->raw_file_count = file_count;
    core->browser_shown_gen = cat_gen;

    if (file_count == -2) {
        core->browser_rescan_pending = true;
        if (be->request_sd_refresh != NULL) {
            be->request_sd_refresh(be->ctx);
        }
        (void)gsp_main_modal_cnt_lbl_set_text(core->ui, "Scanning...");
        (void)gsp_main_modal_empty_info_set_text(core->ui, "Scanning /sdcard directory...");
        (void)gsp_main_modal_empty_info_set_visible(core->ui, true);
        (void)gsp_main_modal_empty_err_set_visible(core->ui, false);
        (void)gsp_main_modal_empty_none_set_visible(core->ui, false);
        if (core->modal_list != ESP_GSP_LIST_NONE) {
            (void)gsp_main_modal_list_set_total(core->ui, core->modal_list, 0U);
        }
        return;
    }

    if (file_count < 0) {
        (void)gsp_main_modal_cnt_lbl_set_text(core->ui, core->browser_rescan_pending ? "Scanning..." : "SD absent");
        (void)gsp_main_modal_empty_err_set_text(core->ui,
                                                "MicroSD card not detected. Insert FAT32 card and tap Rescan.");
        (void)gsp_main_modal_empty_info_set_visible(core->ui, false);
        (void)gsp_main_modal_empty_err_set_visible(core->ui, true);
        (void)gsp_main_modal_empty_none_set_visible(core->ui, false);
        if (core->modal_list != ESP_GSP_LIST_NONE) {
            (void)gsp_main_modal_list_set_total(core->ui, core->modal_list, 0U);
        }
        return;
    }

    char cnt_buf[32];
    if (core->browser_rescan_pending) {
        snprintf(cnt_buf, sizeof(cnt_buf), "Scanning...");
    } else {
        snprintf(cnt_buf, sizeof(cnt_buf), "%d file%s", file_count, file_count == 1 ? "" : "s");
    }
    (void)gsp_main_modal_cnt_lbl_set_text(core->ui, cnt_buf);

    if (file_count == 0) {
        (void)gsp_main_modal_empty_none_set_text(
            core->ui,
            is_nam ? "No .nam or .namb files found in /sdcard root." : "No .wav Cabinet IR files found in /sdcard root.");
        (void)gsp_main_modal_empty_info_set_visible(core->ui, false);
        (void)gsp_main_modal_empty_err_set_visible(core->ui, false);
        (void)gsp_main_modal_empty_none_set_visible(core->ui, true);
        if (core->modal_list != ESP_GSP_LIST_NONE) {
            (void)gsp_main_modal_list_set_total(core->ui, core->modal_list, 0U);
        }
        return;
    }

    (void)gsp_main_modal_empty_info_set_visible(core->ui, false);
    (void)gsp_main_modal_empty_err_set_visible(core->ui, false);
    (void)gsp_main_modal_empty_none_set_visible(core->ui, false);

    char active_name[UI_BACKEND_NAME_MAX + 1] = "";
    bool has_active = false;
    if (is_nam) {
        ui_model_info_t cur = {0};
        be->get_model_info(be->ctx, &cur);
        has_active = cur.loaded;
        snprintf(active_name, sizeof(active_name), "%s", cur.name);
    } else {
        ui_ir_info_t cur = {0};
        be->get_ir_info(be->ctx, &cur);
        has_active = cur.loaded;
        snprintf(active_name, sizeof(active_name), "%s", cur.name);
    }

    /* Populate the inactive catalog snapshot buffer first, then publish atomically before list refresh. */
    const int next_buf = (atomic_load_explicit(&core->active_cat_buf, memory_order_relaxed) ^ 1) & 1;
    ui_catalog_snapshot_t *snap = &core->cat_bufs[next_buf];
    snap->count = file_count;
    snap->active_idx = -1;

    for (int i = 0; i < file_count && i < UI_BACKEND_MAX_FILES; ++i) {
        const bool active = has_active && (ascii_strcasecmp(active_name, core->raw_files[i]) == 0);
        if (active) {
            snap->active_idx = i;
        }
        snprintf(snap->rows[i], sizeof(snap->rows[i]), "%s  %s",
                 active ? "\xE2\x97\x86" : "\xE2\x80\xA2", core->raw_files[i]);
    }

    atomic_store_explicit(&core->active_cat_buf, next_buf, memory_order_release);

    if (core->modal_list != ESP_GSP_LIST_NONE) {
        (void)gsp_main_modal_list_set_total(core->ui, core->modal_list, (uint32_t)file_count);
        (void)gsp_main_modal_list_refresh(core->ui, core->modal_list);
        const int target_row = (snap->active_idx > 2) ? (snap->active_idx - 2) : 0;
        (void)esp_gsp_list_scroll_to(core->ui, core->modal_list, target_row * 56);
    }
}

static void set_tel_line_if_changed(ui_core_t *core, int idx, const char *line)
{
    if (strcmp(line, core->last_tel_lines[idx]) == 0) {
        return;
    }
    snprintf(core->last_tel_lines[idx], sizeof(core->last_tel_lines[idx]), "%s", line);
    switch (idx) {
    case 0:  (void)gsp_main_tel_line_0_set_text(core->ui, line); break;
    case 1:  (void)gsp_main_tel_line_1_set_text(core->ui, line); break;
    case 2:  (void)gsp_main_tel_line_2_set_text(core->ui, line); break;
    case 3:  (void)gsp_main_tel_line_3_set_text(core->ui, line); break;
    case 4:  (void)gsp_main_tel_line_4_set_text(core->ui, line); break;
    case 5:  (void)gsp_main_tel_line_5_set_text(core->ui, line); break;
    case 6:  (void)gsp_main_tel_line_6_set_text(core->ui, line); break;
    case 7:  (void)gsp_main_tel_line_7_set_text(core->ui, line); break;
    case 8:  (void)gsp_main_tel_line_8_set_text(core->ui, line); break;
    case 9:  (void)gsp_main_tel_line_9_set_text(core->ui, line); break;
    case 10: (void)gsp_main_tel_line_10_set_text(core->ui, line); break;
    default: break;
    }
}

static void sync_remote_header_controls(ui_core_t *core, const ui_remote_status_t *rem)
{
    const ui_backend_t *be = core->backend;
    if (!be->caps.has_remote_load) {
        return;
    }

    const int btn_state = rem->transitioning ? 1 : (rem->active ? 2 : 0);
    if (btn_state != core->last_remote_btn_state) {
        core->last_remote_btn_state = btn_state;
        if (btn_state == 2) {
            (void)gsp_main_remote_load_lbl_set_text(core->ui, "Stop Web Load");
            (void)gsp_main_remote_load_btn_set_color_rgb888(core->ui, 0x15362CU);
            (void)gsp_main_theme_set_remote_load_border_rgb888(core->ui, 0x3AD29FU);
        } else if (btn_state == 1) {
            (void)gsp_main_remote_load_lbl_set_text(core->ui, "Switching...");
            (void)gsp_main_remote_load_btn_set_color_rgb888(core->ui, 0x222938U);
            (void)gsp_main_theme_set_remote_load_border_rgb888(core->ui, 0x6E7C94U);
        } else {
            (void)gsp_main_remote_load_lbl_set_text(core->ui, "Web Load");
            (void)gsp_main_remote_load_btn_set_color_rgb888(core->ui, 0x1B2432U);
            (void)gsp_main_theme_set_remote_load_border_rgb888(core->ui, 0x2EA8FFU);
        }
    }

    const char *hdr = (rem->active || rem->transitioning) ? "ESP-NAM Remote Web Loader" : "ESP-NAM Engine & Telemetry";
    if (strcmp(hdr, core->last_settings_hdr) != 0) {
        snprintf(core->last_settings_hdr, sizeof(core->last_settings_hdr), "%s", hdr);
        (void)gsp_main_settings_hdr_lbl_set_text(core->ui, hdr);
    }
}

static void update_settings_modal_text(ui_core_t *core, const ui_dsp_stats_t *st)
{
    if (!core->settings_open) {
        return;
    }

    const ui_backend_t *be = core->backend;
    ui_remote_status_t rem = {0};
    if (be->caps.has_remote_load && be->get_remote_status != NULL) {
        be->get_remote_status(be->ctx, &rem);
    }
    sync_remote_header_controls(core, &rem);

    if (rem.active || rem.transitioning) {
        char line[224];
        snprintf(line, sizeof(line), "Mode:               %s",
                 rem.transitioning ? "SWITCHING REMOTE LOAD STATE (updating radio & DSP...)"
                                   : "REMOTE LOAD STATE ACTIVE  (NAM DSP paused - dry passthrough)");
        set_tel_line_if_changed(core, 0, line);

        if (rem.open_auth) {
            snprintf(line, sizeof(line), "Step 1 - Wi-Fi:     Connect phone or PC to network \"%s\"  (Open AP)",
                     rem.ssid[0] != '\0' ? rem.ssid : "ESP-NAM");
        } else {
            snprintf(line, sizeof(line),
                     "Step 1 - Wi-Fi:     Connect phone or PC to network \"%s\"  (WPA2 Pass: %s)",
                     rem.ssid[0] != '\0' ? rem.ssid : "ESP-NAM", rem.password);
        }
        set_tel_line_if_changed(core, 1, line);

        snprintf(line, sizeof(line),
                 "Step 2 - Browser:   Open  http://%s  to upload .nam / .namb / .wav files",
                 rem.ip_addr[0] != '\0' ? rem.ip_addr : "192.168.4.1");
        set_tel_line_if_changed(core, 2, line);

        if (rem.sd_mounted) {
            snprintf(line, sizeof(line),
                     "Clients & Storage:  %d client%s connected   |   /sdcard free: %.1f MB   |   Uploaded: %d",
                     rem.sta_count, rem.sta_count == 1 ? "" : "s", rem.sd_free_mb, rem.uploaded_count);
        } else {
            snprintf(line, sizeof(line),
                     "Clients & Storage:  %d client%s connected   |   MicroSD NOT MOUNTED (insert FAT32 card)",
                     rem.sta_count, rem.sta_count == 1 ? "" : "s");
        }
        set_tel_line_if_changed(core, 3, line);

        snprintf(line, sizeof(line), "Resume Targets:     NAM: %.38s   |   CAB: %.38s",
                 rem.target_model[0] != '\0' ? rem.target_model : "none",
                 rem.target_ir[0] != '\0' ? rem.target_ir : "none");
        set_tel_line_if_changed(core, 4, line);

        if (rem.uploading) {
            snprintf(line, sizeof(line), "Transfer Status:    Uploading %.36s (%lu / %lu KB - %d%%)",
                     rem.upload_name, (unsigned long)rem.upload_rx_kb, (unsigned long)rem.upload_total_kb,
                     rem.upload_pct);
        } else if (rem.calibrating && rem.cal_stage[0] != '\0') {
            snprintf(line, sizeof(line), "Calibration:        %s", rem.cal_stage);
        } else {
            snprintf(line, sizeof(line),
                     "Transfer Status:    Ready - waiting for browser upload (tap Stop Web Load when done)");
        }
        set_tel_line_if_changed(core, 5, line);

        for (int i = 0; i < 5; ++i) {
            if (i < rem.log_count && rem.logs[i][0] != '\0') {
                snprintf(line, sizeof(line), "Log:  %s", rem.logs[i]);
            } else {
                line[0] = '\0';
            }
            set_tel_line_if_changed(core, 6 + i, line);
        }
        return;
    }

    ui_model_info_t info = {0};
    ui_ir_info_t ir_info = {0};
    ui_uac_status_t uac = {0};
    ui_heap_info_t heap = {0};
    be->get_model_info(be->ctx, &info);
    be->get_ir_info(be->ctx, &ir_info);
    be->get_uac_status(be->ctx, &uac);
    be->get_heap_info(be->ctx, &heap);

    const double cpu_hz = (st->cpu_hz > 0U) ? (double)st->cpu_hz : 400000000.0;
    const double proc_ms = (st->cycles_mean == 0U) ? 0.0 : ((double)st->cycles_mean * 1000.0) / cpu_hz;
    const double max_ms = (st->cycles_max == 0U) ? 0.0 : ((double)st->cycles_max * 1000.0) / cpu_hz;
    const double ir_ms = (st->ir_cycles == 0U) ? 0.0 : ((double)st->ir_cycles * 1000.0) / cpu_hz;
    const double total_lat_ms = compute_active_latency_ms(core, st, &uac);

    char in_act[24];
    char out_act[24];
    if (st->in_route_active == UI_ROUTE_USB) {
        if (uac.rx.connected && uac.rx.uac_version >= 1U) {
            snprintf(in_act, sizeof(in_act), "USB UAC %u.0 (%s)", uac.rx.uac_version, uac.rx.high_speed ? "HS" : "FS");
        } else {
            snprintf(in_act, sizeof(in_act), "USB UAC");
        }
    } else {
        snprintf(in_act, sizeof(in_act), "M144 I2S");
    }
    if (st->out_route_active == UI_ROUTE_USB) {
        if (uac.tx.connected && uac.tx.uac_version >= 1U) {
            snprintf(out_act, sizeof(out_act), "USB UAC %u.0 (%s)", uac.tx.uac_version, uac.tx.high_speed ? "HS" : "FS");
        } else {
            snprintf(out_act, sizeof(out_act), "USB UAC");
        }
    } else {
        snprintf(out_act, sizeof(out_act), "M144 I2S");
    }
    const char *codec_s = be->caps.has_codec ? (st->i2s_available ? "Online (ES8388 @ 0x10)" : "Offline") : "Disabled";

    char line[224];
    snprintf(line, sizeof(line), "Audio Routing:      IN: %s   |   OUT: %s   |   ES8388: %s", in_act, out_act, codec_s);
    set_tel_line_if_changed(core, 0, line);

    if (be->caps.has_usb_audio) {
        if (uac.rx.connected && uac.rx.format_supported) {
            snprintf(line, sizeof(line),
                     "USB Host RX (In):   UAC%u %s \"%.20s\" (%04x:%04x)  48k / %ub (%uB) / %uch [Ch%d]  Fill %" PRIu32
                     "f  U/O %" PRIu32 "/%" PRIu32,
                     uac.rx.uac_version ? uac.rx.uac_version : 1U, uac.rx.high_speed ? "HS" : "FS",
                     uac.rx.product, uac.rx.vid, uac.rx.pid, uac.rx.bit_resolution, uac.rx.subframe_size,
                     uac.rx.channels, st->usb_in_ch, uac.rx.ring_fill_frames, uac.rx.underruns, uac.rx.overruns);
        } else if (uac.rx.connected) {
            snprintf(line, sizeof(line),
                     "USB Host RX (In):   UAC%u %s \"%.24s\" (%04x:%04x)  Unsupported (no 48 kHz PCM)",
                     uac.rx.uac_version ? uac.rx.uac_version : 1U, uac.rx.high_speed ? "HS" : "FS",
                     uac.rx.product, uac.rx.vid, uac.rx.pid);
        } else {
            snprintf(line, sizeof(line),
                     "USB Host RX (In):   Disconnected (OTG_HS Type-C/A)   |   Selected Input: Ch %d", st->usb_in_ch);
        }
    } else {
        snprintf(line, sizeof(line), "USB Host RX (In):   Disabled (CONFIG_ESP_NAM_USB_AUDIO=n)");
    }
    set_tel_line_if_changed(core, 1, line);

    if (be->caps.has_usb_audio) {
        if (uac.tx.connected && uac.tx.format_supported) {
            snprintf(line, sizeof(line),
                     "USB Host TX (Out):  UAC%u %s \"%.20s\" (%04x:%04x)  48k / %ub (%uB) / %uch [Vol %d%%]  Fill %" PRIu32
                     "f  U/O %" PRIu32 "/%" PRIu32,
                     uac.tx.uac_version ? uac.tx.uac_version : 1U, uac.tx.high_speed ? "HS" : "FS",
                     uac.tx.product, uac.tx.vid, uac.tx.pid, uac.tx.bit_resolution, uac.tx.subframe_size,
                     uac.tx.channels, st->usb_out_vol, uac.tx.ring_fill_frames, uac.tx.underruns, uac.tx.overruns);
        } else if (uac.tx.connected) {
            snprintf(line, sizeof(line),
                     "USB Host TX (Out):  UAC%u %s \"%.24s\" (%04x:%04x)  Unsupported (no 48 kHz PCM)",
                     uac.tx.uac_version ? uac.tx.uac_version : 1U, uac.tx.high_speed ? "HS" : "FS",
                     uac.tx.product, uac.tx.vid, uac.tx.pid);
        } else {
            snprintf(line, sizeof(line),
                     "USB Host TX (Out):  Disconnected (OTG_HS Type-C/A)   |   Output Volume: %d%%", st->usb_out_vol);
        }
    } else {
        snprintf(line, sizeof(line), "USB Host TX (Out):  Disabled (CONFIG_ESP_NAM_USB_AUDIO=n)");
    }
    set_tel_line_if_changed(core, 2, line);

    snprintf(line, sizeof(line), "Active Engine:      %s   |   PIE 3ch/8ch Self-Test: %s (max diff %d LSB)",
             info.engine[0] != '\0' ? info.engine : "NAM-RISCV PIE",
             info.pie_self_test_ok ? "PASS" : "FAIL", info.pie_self_test_diff);
    set_tel_line_if_changed(core, 3, line);

    snprintf(line, sizeof(line), "Active Model:       %s", info.loading ? info.pending_name : info.name);
    set_tel_line_if_changed(core, 4, line);

    if (info.loading) {
        snprintf(line, sizeof(line), "Status: %s", info.loading_stage);
    } else if (info.loaded) {
        const char *hit_s =
            info.from_p4cache ? (info.channels == 3 ? ".lite.p4cache HIT" : ".p4cache HIT") : "Freshly Calibrated";
        snprintf(line, sizeof(line),
                 "Calibration: %s   |   RMS Error vs Float: %.6f   |   Channels: %d (slim %.2f)",
                 hit_s, (double)info.rms_error, info.channels, (double)info.slim_value);
    } else {
        snprintf(line, sizeof(line), "Status: Idle (no model loaded)");
    }
    set_tel_line_if_changed(core, 5, line);

    if (be->caps.has_cab_ir) {
        if (ir_info.loaded) {
            const unsigned long sr_khz =
                (ir_info.wav_sample_rate_hz > 0.0 && ir_info.wav_sample_rate_hz < 999000.0)
                    ? (unsigned long)lround(ir_info.wav_sample_rate_hz / 1000.0)
                    : 48UL;
            const unsigned long ir_us = (unsigned long)lround(ir_ms * 1000.0);
            snprintf(line, sizeof(line),
                     "Cabinet IR:         %.44s (%s)   |   %lu / %d taps (%s, %luk%s, %lu.%03lu ms)",
                     ir_info.name, st->ir_enabled ? "ON" : "MUTED", (unsigned long)ir_info.active_taps,
                     be->caps.cab_ir_max_taps, ir_info.in_sram ? "L2MEM" : "PSRAM", sr_khz,
                     ir_info.resampled ? "->48k" : "", ir_us / 1000UL, ir_us % 1000UL);
        } else {
            snprintf(line, sizeof(line),
                     "Cabinet IR:         None (max %d taps)   |   FIR Self-Test: %s (max err %.6f)",
                     be->caps.cab_ir_max_taps, ir_info.self_test_ok ? "PASS" : "FAIL", (double)ir_info.self_test_max_err);
        }
    } else {
        snprintf(line, sizeof(line), "Cabinet IR:         Disabled (CONFIG_ESP_NAM_CAB_IR=n)");
    }
    set_tel_line_if_changed(core, 6, line);

    if (be->caps.has_tone_eq) {
        snprintf(line, sizeof(line),
                 "3-Band EQ:          %s   |   Bass %.1f (%+.1f dB)  Mid %.1f (%+.1f dB)  Treble %.1f (%+.1f dB)",
                 st->eq_enabled ? "ON" : "OFF", (double)st->eq_bass, (double)eq_dial_to_db_local(st->eq_bass),
                 (double)st->eq_mid, (double)eq_dial_to_db_local(st->eq_mid), (double)st->eq_treble,
                 (double)eq_dial_to_db_local(st->eq_treble));
    } else {
        snprintf(line, sizeof(line), "3-Band EQ:          Disabled (CONFIG_ESP_NAM_TONE_EQ=n)");
    }
    set_tel_line_if_changed(core, 7, line);

    snprintf(line, sizeof(line),
             "Block Processing:   %.3f ms mean  (%.3f ms peak)  /  1.333 ms budget  (%lu / %lu cyc @ %lu MHz)",
             proc_ms, max_ms, (unsigned long)st->cycles_mean, (unsigned long)st->budget_cycles,
             (unsigned long)(st->cpu_hz / 1000000U));
    set_tel_line_if_changed(core, 8, line);

    snprintf(line, sizeof(line),
             "Active Latency:     %.2f ms   |   CPU0 %d%%  CPU1 %d%%   |   Played %lu  Missed %lu  I2S Err %lu",
             total_lat_ms, st->cpu0_busy_pct, st->cpu1_busy_pct, (unsigned long)st->nam_played,
             (unsigned long)st->missed, (unsigned long)st->io_errors);
    set_tel_line_if_changed(core, 9, line);

    snprintf(line, sizeof(line),
             "Free Memory:        Internal %.1f KB (L2MEM DMA %.1f KB)   |   Hex PSRAM %.1f MB",
             heap.internal_free_kb, heap.l2mem_dma_free_kb, heap.psram_free_mb);
    set_tel_line_if_changed(core, 10, line);
}

static void sync_fps_label(ui_core_t *core, const ui_dsp_stats_t *st, bool from_fps_window)
{
    char fps_txt[32];
    if (core->fps_valid) {
        snprintf(fps_txt, sizeof(fps_txt), "%" PRIu32 " fps | %d%% | %d%%",
                 core->current_fps, st->cpu0_busy_pct, st->cpu1_busy_pct);
    } else {
        snprintf(fps_txt, sizeof(fps_txt), "-- fps | %d%% | %d%%", st->cpu0_busy_pct, st->cpu1_busy_pct);
    }
    if (strcmp(fps_txt, core->last_fps_text) != 0) {
        snprintf(core->last_fps_text, sizeof(core->last_fps_text), "%s", fps_txt);
        (void)gsp_main_fps_lbl_set_text(core->ui, fps_txt);
        core->fps_self_redraw = from_fps_window;
    }
}

static void sample_fps_window(ui_core_t *core, const ui_dsp_stats_t *st, bool modal_open)
{
    const int64_t now_us = core->backend->now_us(core->backend->ctx);
    const uint32_t total_frames = esp_gsp_frame_count(core->ui);
    if (core->fps_window_start_us == 0) {
        core->fps_window_start_us = now_us;
        core->last_frame_cnt = total_frames;
        return;
    }
    const int64_t elapsed_us = now_us - core->fps_window_start_us;
    if (elapsed_us < 1000000LL) {
        return;
    }

    uint32_t frames = total_frames - core->last_frame_cnt;
    core->last_frame_cnt = total_frames;
    core->fps_window_start_us = now_us;

    if (frames == 1U && core->fps_self_redraw) {
        frames = 0U;
    }
    core->fps_self_redraw = false;

    core->current_fps = (uint32_t)(((int64_t)frames * 1000000LL + (elapsed_us / 2)) / elapsed_us);
    core->fps_valid = true;

    if (!modal_open) {
        sync_fps_label(core, st, true);
    }
}

static void start_cap_drag(ui_core_t *core, int knob_idx)
{
    if (!core->knobs[knob_idx].enabled) {
        return;
    }
    core->cap_drag_knob = knob_idx;
    core->cap_drag_start_y = atomic_load_explicit(&core->ptr_y, memory_order_acquire);
    core->cap_drag_start_step = core->knobs[knob_idx].step;
    core->cap_dragging = false;
    atomic_store_explicit(&core->cap_held_knob, knob_idx, memory_order_release);
}

static void end_cap_drag(ui_core_t *core)
{
    atomic_store_explicit(&core->cap_held_knob, -1, memory_order_release);
    core->cap_drag_knob = -1;
    core->cap_dragging = false;
}

static void process_cap_drag_motion(ui_core_t *core)
{
    const int idx = core->cap_drag_knob;
    if (idx < 0 || idx >= UI_KNOB_COUNT) {
        return;
    }
    if (!atomic_load_explicit(&core->ptr_pressed, memory_order_acquire)) {
        end_cap_drag(core);
        return;
    }

    const int32_t cur_y = atomic_load_explicit(&core->ptr_y, memory_order_relaxed);
    const int32_t dy = core->cap_drag_start_y - cur_y; /* Upward drag turns knob clockwise */
    if (!core->cap_dragging && abs((int)dy) >= 4) {
        core->cap_dragging = true;
        core->suppress_knob_tap[idx] = true;
        core->knobs[idx].last_tap_us = 0;
    }
    if (!core->cap_dragging) {
        return;
    }

    const ui_knob_state_t *kw = &core->knobs[idx];
    const int32_t span = kw->max_step - kw->min_step;
    const int32_t numer = dy * span + ((dy >= 0) ? (UI_CAP_FULL_SWEEP_PX / 2) : -(UI_CAP_FULL_SWEEP_PX / 2));
    int next_step = core->cap_drag_start_step + (int)(numer / UI_CAP_FULL_SWEEP_PX);
    if (next_step < kw->min_step) {
        next_step = kw->min_step;
    } else if (next_step > kw->max_step) {
        next_step = kw->max_step;
    }
    if (next_step != kw->step) {
        apply_knob_step(core, idx, next_step, true);
    }
}

static void handle_queued_cmd(ui_core_t *core, ui_cmd_t cmd)
{
    const ui_backend_t *be = core->backend;
    if (cmd.kind == UI_CMD_PTR_RELEASE) {
        end_cap_drag(core);
        return;
    }

    switch ((gsp_main_action_t)cmd.action) {
    case GSP_MAIN_ACTION_KNOB_IN_ARC_CHANGED:
        apply_knob_step(core, KNOB_INPUT, (int)(int32_t)cmd.arg, false);
        break;
    case GSP_MAIN_ACTION_KNOB_THR_ARC_CHANGED:
        apply_knob_step(core, KNOB_THRESH, (int)(int32_t)cmd.arg, false);
        break;
    case GSP_MAIN_ACTION_KNOB_BASS_ARC_CHANGED:
        apply_knob_step(core, KNOB_BASS, (int)(int32_t)cmd.arg, false);
        break;
    case GSP_MAIN_ACTION_KNOB_MID_ARC_CHANGED:
        apply_knob_step(core, KNOB_MID, (int)(int32_t)cmd.arg, false);
        break;
    case GSP_MAIN_ACTION_KNOB_TREB_ARC_CHANGED:
        apply_knob_step(core, KNOB_TREBLE, (int)(int32_t)cmd.arg, false);
        break;
    case GSP_MAIN_ACTION_KNOB_OUT_ARC_CHANGED:
        apply_knob_step(core, KNOB_OUTPUT, (int)(int32_t)cmd.arg, false);
        break;

    case GSP_MAIN_ACTION_KNOB_IN_CAP_PRESS:   start_cap_drag(core, KNOB_INPUT); break;
    case GSP_MAIN_ACTION_KNOB_THR_CAP_PRESS:  start_cap_drag(core, KNOB_THRESH); break;
    case GSP_MAIN_ACTION_KNOB_BASS_CAP_PRESS: start_cap_drag(core, KNOB_BASS); break;
    case GSP_MAIN_ACTION_KNOB_MID_CAP_PRESS:  start_cap_drag(core, KNOB_MID); break;
    case GSP_MAIN_ACTION_KNOB_TREB_CAP_PRESS: start_cap_drag(core, KNOB_TREBLE); break;
    case GSP_MAIN_ACTION_KNOB_OUT_CAP_PRESS:  start_cap_drag(core, KNOB_OUTPUT); break;

    case GSP_MAIN_ACTION_KNOB_IN_CAP_REL:
    case GSP_MAIN_ACTION_KNOB_THR_CAP_REL:
    case GSP_MAIN_ACTION_KNOB_BASS_CAP_REL:
    case GSP_MAIN_ACTION_KNOB_MID_CAP_REL:
    case GSP_MAIN_ACTION_KNOB_TREB_CAP_REL:
    case GSP_MAIN_ACTION_KNOB_OUT_CAP_REL:
        if (!atomic_load_explicit(&core->ptr_pressed, memory_order_acquire)) {
            end_cap_drag(core);
        }
        break;

    case GSP_MAIN_ACTION_KNOB_IN_TAP:   handle_knob_tap(core, KNOB_INPUT); break;
    case GSP_MAIN_ACTION_KNOB_THR_TAP:  handle_knob_tap(core, KNOB_THRESH); break;
    case GSP_MAIN_ACTION_KNOB_BASS_TAP: handle_knob_tap(core, KNOB_BASS); break;
    case GSP_MAIN_ACTION_KNOB_MID_TAP:  handle_knob_tap(core, KNOB_MID); break;
    case GSP_MAIN_ACTION_KNOB_TREB_TAP: handle_knob_tap(core, KNOB_TREBLE); break;
    case GSP_MAIN_ACTION_KNOB_OUT_TAP:  handle_knob_tap(core, KNOB_OUTPUT); break;

    case GSP_MAIN_ACTION_GATE_SWITCH_CHANGED: {
        bool checked = (core->gate_en == 0);
        if (gsp_main_gate_switch_get_checked(core->ui, &checked) != ESP_OK) {
            checked = (core->gate_en == 0);
        }
        const int en = checked ? 1 : 0;
        core->gate_en = en;
        core->last_gate_en = en;
        const float thr_db = (float)core->knobs[KNOB_THRESH].last_tenths * 0.1f;
        if (be->set_gate != NULL) {
            be->set_gate(be->ctx, en, thr_db, core->gate_rel_ms);
        }
        break;
    }

    case GSP_MAIN_ACTION_EQ_SWITCH_CHANGED: {
        bool checked = (core->eq_en == 0);
        if (gsp_main_eq_switch_get_checked(core->ui, &checked) != ESP_OK) {
            checked = (core->eq_en == 0);
        }
        const int en = checked ? 1 : 0;
        core->eq_en = en;
        core->last_eq_en = en;
        update_eq_state_badge(core, en);
        push_eq_from_knobs(core);
        break;
    }

    case GSP_MAIN_ACTION_BYPASS_CLICK: {
        ui_dsp_stats_t st = {0};
        be->get_dsp_stats(be->ctx, &st);
        const int next = st.bypass ? 0 : 1;
        if (be->set_bypass != NULL) {
            be->set_bypass(be->ctx, next);
        }
        apply_bypass_visual(core, next);
        break;
    }

    case GSP_MAIN_ACTION_IN_ROUTE_CLICK: {
        if (!be->caps.has_codec || !be->caps.has_usb_audio) {
            break;
        }
        ui_dsp_stats_t st = {0};
        be->get_dsp_stats(be->ctx, &st);
        if (st.i2s_available == 0) {
            break;
        }
        const int next = (st.in_route_active == UI_ROUTE_USB) ? UI_ROUTE_I2S : UI_ROUTE_USB;
        if (be->set_routes != NULL) {
            be->set_routes(be->ctx, next, st.out_route_pref);
        }
        be->get_dsp_stats(be->ctx, &st);
        ui_uac_status_t uac = {0};
        be->get_uac_status(be->ctx, &uac);
        update_route_pills(core, &st, &uac);
        break;
    }

    case GSP_MAIN_ACTION_OUT_ROUTE_CLICK: {
        if (!be->caps.has_codec || !be->caps.has_usb_audio) {
            break;
        }
        ui_dsp_stats_t st = {0};
        be->get_dsp_stats(be->ctx, &st);
        if (st.i2s_available == 0) {
            break;
        }
        const int next = (st.out_route_active == UI_ROUTE_USB) ? UI_ROUTE_I2S : UI_ROUTE_USB;
        if (be->set_routes != NULL) {
            be->set_routes(be->ctx, st.in_route_pref, next);
        }
        be->get_dsp_stats(be->ctx, &st);
        ui_uac_status_t uac = {0};
        be->get_uac_status(be->ctx, &uac);
        update_route_pills(core, &st, &uac);
        break;
    }

    case GSP_MAIN_ACTION_USB_CH_CLICK: {
        ui_dsp_stats_t st = {0};
        be->get_dsp_stats(be->ctx, &st);
        const int next_ch = (st.usb_in_ch == 2) ? 1 : 2;
        if (be->set_usb_in_ch != NULL) {
            be->set_usb_in_ch(be->ctx, next_ch);
        }
        be->get_dsp_stats(be->ctx, &st);
        ui_uac_status_t uac = {0};
        be->get_uac_status(be->ctx, &uac);
        update_route_pills(core, &st, &uac);
        break;
    }

    case GSP_MAIN_ACTION_NAM_SLIM_CLICK: {
        ui_model_info_t info = {0};
        be->get_model_info(be->ctx, &info);
        if (info.loaded && info.is_slimmable && be->request_model_slim != NULL) {
            const float next = (info.slim_value < 0.5f) ? 1.0f : 0.0f;
            be->request_model_slim(be->ctx, next);
        }
        break;
    }

    case GSP_MAIN_ACTION_IR_META_CLICK: {
        if (!be->caps.has_cab_ir) {
            break;
        }
        ui_ir_info_t info = {0};
        be->get_ir_info(be->ctx, &info);
        if (!info.loaded) {
            break;
        }
        ui_dsp_stats_t st = {0};
        be->get_dsp_stats(be->ctx, &st);
        const int next = st.ir_enabled ? 0 : 1;
        if (be->set_ir_enabled != NULL) {
            be->set_ir_enabled(be->ctx, next);
        }
        break;
    }

    case GSP_MAIN_ACTION_NAM_BROWSE_CLICK:
        core->browser_is_ir = false;
        core->browser_rescan_pending = false;
        core->browser_open = true;
        populate_browser_modal(core);
        (void)gsp_main_rack_body_set_visible(core->ui, false);
        (void)gsp_main_browser_modal_set_visible(core->ui, true);
        break;

    case GSP_MAIN_ACTION_IR_BROWSE_CLICK:
        if (!be->caps.has_cab_ir) {
            break;
        }
        core->browser_is_ir = true;
        core->browser_rescan_pending = false;
        core->browser_open = true;
        populate_browser_modal(core);
        (void)gsp_main_rack_body_set_visible(core->ui, false);
        (void)gsp_main_browser_modal_set_visible(core->ui, true);
        break;

    case GSP_MAIN_ACTION_BROWSER_CLOSED:
        core->browser_open = false;
        core->tick_div = 0U;
        (void)gsp_main_rack_body_set_visible(core->ui, true);
        break;

    case GSP_MAIN_ACTION_MODAL_RESCAN_CLICK:
        core->browser_rescan_pending = true;
        (void)gsp_main_modal_cnt_lbl_set_text(core->ui, "Scanning...");
        if (be->request_sd_refresh != NULL) {
            be->request_sd_refresh(be->ctx);
        }
        break;

    case GSP_MAIN_ACTION_MODAL_ROW_CLICK:
        if ((int)cmd.item >= 0 && (int)cmd.item < core->raw_file_count) {
            if (!core->browser_is_ir) {
                if (be->request_model_load != NULL) {
                    be->request_model_load(be->ctx, core->raw_files[cmd.item]);
                }
            } else {
                if (be->set_ir_enabled != NULL) {
                    be->set_ir_enabled(be->ctx, 1);
                }
                if (be->request_ir_load != NULL) {
                    be->request_ir_load(be->ctx, core->raw_files[cmd.item]);
                }
            }
        }
        core->browser_open = false;
        core->tick_div = 0U;
        (void)gsp_main_browser_modal_set_visible(core->ui, false);
        (void)gsp_main_rack_body_set_visible(core->ui, true);
        break;

    case GSP_MAIN_ACTION_NAM_PREV_CLICK:
        if (be->request_model_step != NULL) {
            be->request_model_step(be->ctx, -1);
        }
        break;

    case GSP_MAIN_ACTION_NAM_NEXT_CLICK:
        if (be->request_model_step != NULL) {
            be->request_model_step(be->ctx, 1);
        }
        break;

    case GSP_MAIN_ACTION_NAM_CLEAR_CLICK:
        if (be->request_model_load != NULL) {
            be->request_model_load(be->ctx, "none");
        }
        break;

    case GSP_MAIN_ACTION_IR_PREV_CLICK:
        if (be->caps.has_cab_ir) {
            if (be->set_ir_enabled != NULL) {
                be->set_ir_enabled(be->ctx, 1);
            }
            if (be->request_ir_step != NULL) {
                be->request_ir_step(be->ctx, -1);
            }
        }
        break;

    case GSP_MAIN_ACTION_IR_NEXT_CLICK:
        if (be->caps.has_cab_ir) {
            if (be->set_ir_enabled != NULL) {
                be->set_ir_enabled(be->ctx, 1);
            }
            if (be->request_ir_step != NULL) {
                be->request_ir_step(be->ctx, 1);
            }
        }
        break;

    case GSP_MAIN_ACTION_IR_CLEAR_CLICK:
        if (be->caps.has_cab_ir && be->request_ir_load != NULL) {
            be->request_ir_load(be->ctx, "none");
        }
        break;

    case GSP_MAIN_ACTION_SETTINGS_OPEN: {
        core->settings_open = true;
        ui_dsp_stats_t st = {0};
        be->get_dsp_stats(be->ctx, &st);
        update_settings_modal_text(core, &st);
        break;
    }

    case GSP_MAIN_ACTION_SETTINGS_CLOSED: {
        core->settings_open = false;
        core->tick_div = 0U;
        if (be->caps.has_remote_load && be->get_remote_status != NULL && be->request_remote_mode != NULL) {
            ui_remote_status_t rem = {0};
            be->get_remote_status(be->ctx, &rem);
            if (rem.active || rem.transitioning) {
                be->request_remote_mode(be->ctx, false);
            }
        }
        break;
    }

    case GSP_MAIN_ACTION_REMOTE_LOAD_CLICK: {
        if (be->caps.has_remote_load && be->get_remote_status != NULL && be->request_remote_mode != NULL) {
            ui_remote_status_t rem = {0};
            be->get_remote_status(be->ctx, &rem);
            if (!rem.transitioning) {
                be->request_remote_mode(be->ctx, !rem.active);
            }
            ui_dsp_stats_t st = {0};
            be->get_dsp_stats(be->ctx, &st);
            update_settings_modal_text(core, &st);
        }
        break;
    }

    case GSP_MAIN_ACTION_SETTINGS_RESET_CLICK: {
        if (be->reset_perf_stats != NULL) {
            be->reset_perf_stats(be->ctx);
        }
        ui_dsp_stats_t st = {0};
        be->get_dsp_stats(be->ctx, &st);
        update_settings_modal_text(core, &st);
        break;
    }

    default:
        break;
    }
}

esp_gsp_err_t ui_core_init(ui_core_t *core, esp_gsp_handle_t ui, const ui_backend_t *backend)
{
    if (core == NULL || ui == NULL || backend == NULL) {
        return ESP_GSP_ERR_INVALID_ARG;
    }

    memset(core, 0, sizeof(*core));
    core->backend = backend;
    core->ui = ui;
    core->modal_list = ESP_GSP_LIST_NONE;
    core->cap_drag_knob = -1;
    atomic_init(&core->cmd_head, 0U);
    atomic_init(&core->cmd_tail, 0U);
    atomic_init(&core->ptr_x, 0);
    atomic_init(&core->ptr_y, 0);
    atomic_init(&core->ptr_pressed, false);
    atomic_init(&core->cap_held_knob, -1);
    atomic_init(&core->in_meter.lit, 0);
    atomic_init(&core->out_meter.lit, 0);
    atomic_init(&core->active_cat_buf, 0);

    core->in_meter.last_lit = -1;
    core->in_meter.last_db_tenths = -9999;
    core->out_meter.last_lit = -1;
    core->out_meter.last_db_tenths = -9999;
    core->last_bypass = -1;
    core->last_gate_en = -1;
    core->last_gate_vis = 2;
    core->last_eq_en = -1;
    core->last_usb_ch = -1;
    core->last_in_route_mode = ROUTE_MODE_I2S;
    core->last_in_route_border = 0x2EA8FFU;
    core->last_in_route_bg = 0x101318U;
    core->last_out_route_mode = ROUTE_MODE_I2S;
    core->last_out_route_border = 0x2EA8FFU;
    core->last_out_route_bg = 0x101318U;
    core->last_nam_color_slot = BAR_COLOR_IDLE;
    core->last_nam_border = 0x262F3FU;
    core->last_nam_meta_border = 0x262F3FU;
    core->last_ir_color_slot = BAR_COLOR_IDLE;
    core->last_ir_border = 0x262F3FU;
    core->last_ir_meta_border = 0x262F3FU;
    core->last_remote_btn_state = -1;
    snprintf(core->last_settings_hdr, sizeof(core->last_settings_hdr), "ESP-NAM Engine & Telemetry");

    ui_dsp_stats_t init_st = {0};
    backend->get_dsp_stats(backend->ctx, &init_st);
    core->gate_en = init_st.gate_enabled;
    core->gate_rel_ms = init_st.gate_release_ms;
    core->eq_en = init_st.eq_enabled;

    static const struct {
        int min_s, max_s, def_s, step_t;
        bool dial;
    } kDefs[UI_KNOB_COUNT] = {
        {-40,  40,    0, 5, false}, /* Input */
        {-160, -40, -120, 5, false}, /* Threshold */
        {0,   100,   50, 1, true }, /* Bass */
        {0,   100,   50, 1, true }, /* Middle */
        {0,   100,   50, 1, true }, /* Treble */
        {-40,  40,    0, 5, false}, /* Output */
    };
    const float init_vals[UI_KNOB_COUNT] = {
        init_st.input_gain_db, init_st.gate_threshold_db, init_st.eq_bass,
        init_st.eq_mid, init_st.eq_treble, init_st.output_trim_db,
    };
    for (int i = 0; i < UI_KNOB_COUNT; ++i) {
        ui_knob_state_t *kw = &core->knobs[i];
        kw->min_step = kDefs[i].min_s;
        kw->max_step = kDefs[i].max_s;
        kw->default_step = kDefs[i].def_s;
        kw->step_tenths = kDefs[i].step_t;
        kw->is_dial = kDefs[i].dial;
        kw->enabled = true;
        kw->step = kDefs[i].def_s;
        kw->last_tenths = -999999;
        kw->last_dot_x = -1;
        kw->last_dot_y = -1;
        sync_knob_from_dsp(core, i, init_vals[i]);
    }

    esp_gsp_err_t err = esp_gsp_on_event(ui, on_ui_event, core);
    if (err != ESP_GSP_OK) {
        return err;
    }
    (void)esp_gsp_set_pointer_observer(ui, on_pointer_sample, core);
    (void)gsp_main_in_meter_canvas_set_draw_cb(ui, draw_meter_canvas, &core->in_meter);
    (void)gsp_main_out_meter_canvas_set_draw_cb(ui, draw_meter_canvas, &core->out_meter);

    /* Bind the recycled /sdcard browser list once for the UI instance lifetime (Contract 1). */
    core->modal_list = gsp_main_modal_list_bind(ui, bind_browser_row, core);

    /* Apply compile-time feature gating matching Kconfig flags. */
    if (!backend->caps.has_noise_gate) {
        disable_knob_group(ui, &core->knobs[KNOB_THRESH], KNOB_THRESH);
        (void)gsp_main_gate_box_set_enabled(ui, false);
        (void)gsp_main_gate_switch_set_enabled(ui, false);
        (void)gsp_main_gate_lbl_open_set_visible(ui, false);
        (void)gsp_main_gate_lbl_off_set_text(ui, "N/A");
        (void)gsp_main_gate_lbl_off_set_visible(ui, true);
    } else {
        (void)gsp_main_gate_switch_set_checked(ui, init_st.gate_enabled != 0);
        core->last_gate_en = init_st.gate_enabled;
        update_gate_state_badge(core, init_st.gate_enabled == 0 ? 0 : (init_st.gate_open ? 2 : 1));
    }

    if (!backend->caps.has_tone_eq) {
        disable_knob_group(ui, &core->knobs[KNOB_BASS], KNOB_BASS);
        disable_knob_group(ui, &core->knobs[KNOB_MID], KNOB_MID);
        disable_knob_group(ui, &core->knobs[KNOB_TREBLE], KNOB_TREBLE);
        (void)gsp_main_eq_box_set_enabled(ui, false);
        (void)gsp_main_eq_switch_set_enabled(ui, false);
        (void)gsp_main_eq_lbl_on_set_visible(ui, false);
        (void)gsp_main_eq_lbl_off_set_text(ui, "N/A");
        (void)gsp_main_eq_lbl_off_set_visible(ui, true);
    } else {
        (void)gsp_main_eq_switch_set_checked(ui, init_st.eq_enabled != 0);
        core->last_eq_en = init_st.eq_enabled;
        update_eq_state_badge(core, init_st.eq_enabled);
    }

    if (!backend->caps.has_cab_ir) {
        (void)gsp_main_ir_bar_set_visible(ui, false);
        (void)gsp_main_nam_bar_set_y(ui, 447);
    }
    if (!backend->caps.has_usb_audio) {
        (void)gsp_main_usb_ch_btn_set_visible(ui, false);
    }
    if (!backend->caps.has_remote_load) {
        (void)gsp_main_remote_load_wrap_set_visible(ui, false);
    }
    if (!backend->caps.has_codec || !backend->caps.has_usb_audio) {
        (void)gsp_main_in_route_btn_set_enabled(ui, false);
        (void)gsp_main_out_route_btn_set_enabled(ui, false);
    }

    apply_bypass_visual(core, init_st.bypass);
    ui_uac_status_t init_uac = {0};
    ui_model_info_t init_m = {0};
    ui_ir_info_t init_ir = {0};
    backend->get_uac_status(backend->ctx, &init_uac);
    backend->get_model_info(backend->ctx, &init_m);
    backend->get_ir_info(backend->ctx, &init_ir);
    update_route_pills(core, &init_st, &init_uac);
    update_nam_bar_state(core, &init_st, &init_m, &init_ir);
    update_ir_bar_state(core, &init_st, &init_ir);
    sync_fps_label(core, &init_st, false);

    return ESP_GSP_OK;
}

void ui_core_service_step(ui_core_t *core, bool run_periodic)
{
    if (core == NULL || core->backend == NULL || core->ui == NULL) {
        return;
    }

    /* 1. Drain queued non-blocking framework events. */
    for (unsigned int n = 0U; n < UI_CMD_QUEUE_CAP; ++n) {
        const unsigned int tail = atomic_load_explicit(&core->cmd_tail, memory_order_relaxed);
        const unsigned int head = atomic_load_explicit(&core->cmd_head, memory_order_acquire);
        if (tail == head) {
            break;
        }
        const ui_cmd_t cmd = core->cmd_ring[tail % UI_CMD_QUEUE_CAP];
        atomic_store_explicit(&core->cmd_tail, tail + 1U, memory_order_release);
        handle_queued_cmd(core, cmd);
    }

    /* 2. Update vertical center-cap knob drag immediately on pointer movement. */
    if (core->cap_drag_knob >= 0) {
        process_cap_drag_motion(core);
    }

    if (!run_periodic) {
        return;
    }

    /* 3. Periodic 30 Hz telemetry, meters, circular marquee, and CLI state sync. */
    const ui_backend_t *be = core->backend;
    ui_dsp_stats_t st = {0};
    be->get_dsp_stats(be->ctx, &st);

    core->gate_en = st.gate_enabled;
    core->gate_rel_ms = st.gate_release_ms;
    core->eq_en = st.eq_enabled;

    const bool modal_open = core->browser_open || core->settings_open;
    sample_fps_window(core, &st, modal_open);

    if (modal_open) {
        core->tick_div++;
        if (core->browser_open) {
            const uint32_t cur_gen = !core->browser_is_ir ? be->get_model_catalog_gen(be->ctx)
                                                          : be->get_ir_catalog_gen(be->ctx);
            ui_sd_status_t sd = {0};
            be->get_sd_status(be->ctx, &sd);
            if (cur_gen != core->browser_shown_gen || (core->browser_rescan_pending && !sd.probing)) {
                core->browser_rescan_pending = false;
                populate_browser_modal(core);
            }
        }
        if (core->settings_open && (core->tick_div % 5U) == 1U) {
            if (be->caps.has_usb_audio && st.usb_in_ch != core->last_usb_ch) {
                core->last_usb_ch = st.usb_in_ch;
                char ch_buf[24];
                snprintf(ch_buf, sizeof(ch_buf), "USB In: Ch %d", st.usb_in_ch);
                (void)gsp_main_usb_ch_lbl_set_text(core->ui, ch_buf);
            }
            update_settings_modal_text(core, &st);
        }
        return;
    }

    update_meter_column(core, &core->in_meter, false, st.input_peak_db);
    update_meter_column(core, &core->out_meter, true, st.output_peak_db);
    apply_bypass_visual(core, st.bypass);

    sync_knob_from_dsp(core, KNOB_INPUT, st.input_gain_db);
    if (be->caps.has_noise_gate) {
        sync_knob_from_dsp(core, KNOB_THRESH, st.gate_threshold_db);
        if (st.gate_enabled != core->last_gate_en) {
            core->last_gate_en = st.gate_enabled;
            (void)gsp_main_gate_switch_set_checked(core->ui, st.gate_enabled != 0);
        }
        update_gate_state_badge(core, st.gate_enabled == 0 ? 0 : (st.gate_open ? 2 : 1));
    }
    if (be->caps.has_tone_eq) {
        sync_knob_from_dsp(core, KNOB_BASS, st.eq_bass);
        sync_knob_from_dsp(core, KNOB_MID, st.eq_mid);
        sync_knob_from_dsp(core, KNOB_TREBLE, st.eq_treble);
        if (st.eq_enabled != core->last_eq_en) {
            core->last_eq_en = st.eq_enabled;
            (void)gsp_main_eq_switch_set_checked(core->ui, st.eq_enabled != 0);
            update_eq_state_badge(core, st.eq_enabled);
        }
    }
    sync_knob_from_dsp(core, KNOB_OUTPUT, st.output_trim_db);

    step_circular_marquees(core);

    core->tick_div++;
    if ((core->tick_div % 5U) == 1U) {
        ui_uac_status_t uac = {0};
        ui_model_info_t m_info = {0};
        ui_ir_info_t ir_info = {0};
        be->get_uac_status(be->ctx, &uac);
        be->get_model_info(be->ctx, &m_info);
        be->get_ir_info(be->ctx, &ir_info);

        update_route_pills(core, &st, &uac);
        update_nam_bar_state(core, &st, &m_info, &ir_info);
        update_ir_bar_state(core, &st, &ir_info);
        sync_fps_label(core, &st, false);

        char tel[192];
        const unsigned long usb_uo = (unsigned long)(uac.rx.underruns + uac.rx.overruns +
                                                     uac.tx.underruns + uac.tx.overruns);
        snprintf(tel, sizeof(tel), "Missed: %lu  |  IO Err: %lu  |  USB U/O: %lu",
                 (unsigned long)st.missed, (unsigned long)st.io_errors, usb_uo);
        if (strcmp(tel, core->last_telemetry_text) != 0) {
            snprintf(core->last_telemetry_text, sizeof(core->last_telemetry_text), "%s", tel);
            (void)gsp_main_telemetry_lbl_set_text(core->ui, tel);
        }
    }
}

void ui_core_quiesce_for_stop(ui_core_t *core)
{
    if (core == NULL || core->ui == NULL) {
        return;
    }
    (void)gsp_main_in_meter_canvas_stop(core->ui);
    (void)gsp_main_out_meter_canvas_stop(core->ui);
    (void)esp_gsp_on_event(core->ui, NULL, NULL);
    (void)esp_gsp_set_pointer_observer(core->ui, NULL, NULL);
}

#ifdef ESP_PLATFORM
esp_gsp_config_t ui_core_bundle_config(void)
{
    return gsp_bundle_config();
}
#endif
