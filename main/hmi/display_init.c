#include "hmi/display_init.h"

#include "bsp/display.h"
#include "bsp/esp-bsp.h"
#include "bsp/touch.h"
#include "esp_log.h"
#include "esp_lv_adapter.h"

static const char *TAG = "display_init";

#define DISPLAY_DRAW_BUF_HEIGHT 10
/* Keep LVGL rendering well below audio_task (19) and nam_stage_b (22). */
#define DISPLAY_LVGL_TASK_PRIO  5
#define DISPLAY_LVGL_TASK_CORE  1
#define DISPLAY_LVGL_STACK_SIZE (12 * 1024)

lv_display_t *display_init(void)
{
    const bsp_display_config_t hw_cfg = {
        .hdmi_resolution = BSP_HDMI_RES_NONE,
        .dsi_bus = {
            .phy_clk_src = 0,
            .lane_bit_rate_mbps = BSP_LCD_MIPI_DSI_LANE_BITRATE_MBPS,
        },
    };

    bsp_lcd_handles_t handles = {0};
    esp_err_t err = bsp_display_new_with_handles(&hw_cfg, &handles);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BSP display init failed: %s", esp_err_to_name(err));
        return NULL;
    }

    esp_lv_adapter_config_t adapter_cfg = ESP_LV_ADAPTER_DEFAULT_CONFIG();
    adapter_cfg.task_priority = DISPLAY_LVGL_TASK_PRIO;
    adapter_cfg.task_core_id = DISPLAY_LVGL_TASK_CORE;
    adapter_cfg.task_stack_size = DISPLAY_LVGL_STACK_SIZE;
    adapter_cfg.stack_in_psram = true;

    err = esp_lv_adapter_init(&adapter_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lv_adapter_init failed: %s", esp_err_to_name(err));
        return NULL;
    }

    esp_lv_adapter_display_config_t disp_cfg = ESP_LV_ADAPTER_DISPLAY_MIPI_DEFAULT_CONFIG(
        handles.panel, handles.io, BSP_LCD_H_RES, BSP_LCD_V_RES, ESP_LV_ADAPTER_ROTATE_0);
    /* DOUBLE_PARTIAL at 10 rows uses 40 KiB L2MEM instead of 120 KiB, preserving L2MEM for NAM-P4 PIE + SDMMC DMA. */
    disp_cfg.tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_DOUBLE_PARTIAL;
    disp_cfg.profile.buffer_height = DISPLAY_DRAW_BUF_HEIGHT;

    lv_display_t *disp = esp_lv_adapter_register_display(&disp_cfg);
    if (disp == NULL) {
        ESP_LOGE(TAG, "esp_lv_adapter_register_display failed");
        return NULL;
    }

    esp_lcd_touch_handle_t touch = NULL;
    err = bsp_touch_new(NULL, &touch);
    if (err == ESP_OK && touch != NULL) {
        const esp_lv_adapter_touch_config_t touch_cfg = ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(disp, touch);
        if (esp_lv_adapter_register_touch(&touch_cfg) == NULL) {
            ESP_LOGW(TAG, "GT911 touch registration failed");
        }
    } else {
        ESP_LOGW(TAG, "GT911 touch init failed: %s", esp_err_to_name(err));
    }

    err = esp_lv_adapter_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lv_adapter_start failed: %s", esp_err_to_name(err));
        return NULL;
    }

    (void)bsp_display_backlight_on();
    ESP_LOGI(TAG, "1024x600 MIPI-DSI + GT911 touch active (LVGL prio %d Core %d)", DISPLAY_LVGL_TASK_PRIO,
             DISPLAY_LVGL_TASK_CORE);
    return disp;
}
