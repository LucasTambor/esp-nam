#pragma once

#include "esp_gsp.h"
#include "hmi/ui_backend.h"

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UI_CMD_QUEUE_CAP 64U
#define UI_KNOB_COUNT    6

typedef enum {
    UI_CMD_GSP_ACTION = 0,
    UI_CMD_PTR_RELEASE = 1,
} ui_cmd_kind_t;

typedef struct {
    uint8_t kind;
    uint16_t action;
    uint32_t arg;
    uint32_t item;
} ui_cmd_t;

typedef struct {
    atomic_int lit;
    int last_lit;
    int last_db_tenths;
} ui_meter_state_t;

typedef struct {
    int min_step;
    int max_step;
    int default_step;
    int step_tenths;
    bool is_dial;
    bool enabled;
    int step;
    int last_tenths;
    int last_dot_x;
    int last_dot_y;
    int64_t last_tap_us;
} ui_knob_state_t;

typedef struct {
    int count;
    int active_idx;
    char rows[UI_BACKEND_MAX_FILES][UI_BACKEND_NAME_MAX + 8];
} ui_catalog_snapshot_t;

typedef struct {
    const ui_backend_t *backend;
    esp_gsp_handle_t ui;
    esp_gsp_list_t modal_list;

    /* Lock-free SPSC ring (render-task callbacks -> application worker). */
    ui_cmd_t cmd_ring[UI_CMD_QUEUE_CAP];
    atomic_uint cmd_head;
    atomic_uint cmd_tail;

    /* Lock-free pointer state for center-cap vertical dragging (render-task -> worker). */
    atomic_int ptr_x;
    atomic_int ptr_y;
    atomic_bool ptr_pressed;
    atomic_int cap_held_knob;

    /* Meter Canvas state (worker updates atomic lit; render-task reads coherently). */
    ui_meter_state_t in_meter;
    ui_meter_state_t out_meter;

    /* Double-buffered immutable catalog snapshots (worker writes inactive, swaps atomic idx; list binder reads). */
    ui_catalog_snapshot_t cat_bufs[2];
    atomic_int active_cat_buf;
    ui_file_row_t raw_files[UI_BACKEND_MAX_FILES];
    int raw_file_count;

    /* Application-owned retained UI state (worker context only). */
    ui_knob_state_t knobs[UI_KNOB_COUNT];
    int cap_drag_knob;
    int32_t cap_drag_start_y;
    int cap_drag_start_step;
    bool cap_dragging;
    bool suppress_knob_tap[UI_KNOB_COUNT];

    bool browser_open;
    bool browser_is_ir;
    bool browser_rescan_pending;
    uint32_t browser_shown_gen;
    bool settings_open;

    int gate_en;
    float gate_rel_ms;
    int eq_en;
    int last_bypass;
    int last_gate_en;
    int last_gate_vis;
    int last_eq_en;
    int last_usb_ch;

    uint32_t last_frame_cnt;
    int64_t fps_window_start_us;
    uint32_t current_fps;
    bool fps_valid;
    bool fps_self_redraw;
    uint32_t tick_div;

    /* Deduplication caches to avoid redundant async setter submissions. */
    char last_fps_text[32];
    char last_rate_text[32];
    char last_in_route_text[32];
    int last_in_route_mode;
    uint32_t last_in_route_border;
    uint32_t last_in_route_bg;
    char last_out_route_text[32];
    int last_out_route_mode;
    uint32_t last_out_route_border;
    uint32_t last_out_route_bg;
    char last_telemetry_text[192];
    char last_detail_text[224];

    char last_nam_raw[192];
    char last_nam_marquee[400];
    int last_nam_color_slot;
    int nam_text_px;
    int nam_period_px;
    int nam_marquee_x;
    char last_nam_arch[32];
    char last_nam_loud[32];
    uint32_t last_nam_border;
    uint32_t last_nam_meta_border;

    char last_ir_raw[192];
    char last_ir_marquee[400];
    int last_ir_color_slot;
    int ir_text_px;
    int ir_period_px;
    int ir_marquee_x;
    char last_ir_top[32];
    char last_ir_sub[32];
    uint32_t last_ir_border;
    uint32_t last_ir_meta_border;

    int last_remote_btn_state;
    char last_settings_hdr[48];
    char last_tel_lines[11][224];
} ui_core_t;

/* Initialize state and install non-blocking GSP callbacks, Canvas direct-draw, and list binder.
 * Safe to invoke from esp_gsp_esp_lcd_start_prepared() callback or gsp_bridge_app_init(). */
esp_gsp_err_t ui_core_init(ui_core_t *core, esp_gsp_handle_t ui, const ui_backend_t *backend);

#ifdef ESP_PLATFORM
/* Return the generated gsp_bundle_config() from C11 translation unit (avoids C++26 C99-designator error). */
esp_gsp_config_t ui_core_bundle_config(void);
#endif

/* Drain queued UI events, process active cap vertical drag, and run one telemetry/meter/marquee tick
 * when `run_periodic` is true. Must be called ONLY from the application worker context. */
void ui_core_service_step(ui_core_t *core, bool run_periodic);

/* Submit Canvas stop and clear event/pointer callbacks before esp_gsp_flush() + esp_gsp_stop()
 * on ESP-IDF teardown (Contract 3). */
void ui_core_quiesce_for_stop(ui_core_t *core);

#ifdef __cplusplus
}
#endif
