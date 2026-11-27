#include "hmi/display_init.h"

#include "bsp/display.h"
#include "bsp/esp-bsp.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_touch_gt911.h"
#include "esp_log.h"
#include "esp_lv_adapter.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "display_init";

#define DISPLAY_DRAW_BUF_HEIGHT 10
/* Keep LVGL rendering well below audio_task (19) and nam_stage_b (22). */
#define DISPLAY_LVGL_TASK_PRIO  5
#define DISPLAY_LVGL_TASK_CORE  1
#define DISPLAY_LVGL_STACK_SIZE (12 * 1024)
/* 40 kHz SCL ensures clean rise times across the 15-pin DSI FPC even when M144's 4.7 kOhm pull-ups are absent. */
#define DISPLAY_TOUCH_I2C_HZ    40000U

static bool probe_gt911_address(i2c_master_bus_handle_t bus, uint8_t dev_addr)
{
    if (bus == NULL) {
        return false;
    }
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = dev_addr,
        .scl_speed_hz = DISPLAY_TOUCH_I2C_HZ,
    };
    i2c_master_dev_handle_t dev = NULL;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &dev) != ESP_OK || dev == NULL) {
        return false;
    }
    uint8_t dummy = 0;
    const esp_err_t r = i2c_master_receive(dev, &dummy, 1, 25);
    (void)i2c_master_bus_rm_device(dev);
    return r == ESP_OK;
}

static esp_err_t try_gt911_address(i2c_master_bus_handle_t bus, uint8_t dev_addr, esp_lcd_touch_handle_t *out_touch)
{
    esp_lcd_panel_io_i2c_config_t io_cfg = ESP_LCD_TOUCH_IO_I2C_GT911_CONFIG();
    io_cfg.dev_addr = dev_addr;
    io_cfg.scl_speed_hz = DISPLAY_TOUCH_I2C_HZ;
    io_cfg.transaction_timeout_ms = 100;

    esp_lcd_panel_io_handle_t io = NULL;
    esp_err_t err = esp_lcd_new_panel_io_i2c(bus, &io_cfg, &io);
    if (err != ESP_OK) {
        return err;
    }

    const esp_lcd_touch_config_t tp_cfg = {
        .x_max = BSP_LCD_H_RES,
        .y_max = BSP_LCD_V_RES,
        .rst_gpio_num = BSP_LCD_TOUCH_RST,
        .int_gpio_num = BSP_LCD_TOUCH_INT,
        .levels = {
            .reset = 0,
            .interrupt = 0,
        },
        .flags = {
            .swap_xy = 0,
            .mirror_x = 1,
            .mirror_y = 1,
        },
    };
    esp_lcd_touch_handle_t tp = NULL;
    err = esp_lcd_touch_new_i2c_gt911(io, &tp_cfg, &tp);
    if (err != ESP_OK) {
        (void)esp_lcd_panel_io_del(io);
        return err;
    }
    *out_touch = tp;
    return ESP_OK;
}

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

    ESP_ERROR_CHECK(bsp_i2c_init());
    i2c_master_bus_handle_t i2c_bus = bsp_i2c_get_handle();
    static const uint8_t kGt911Addrs[2] = {
        ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS,        /* 0x5D when INT strapped low at RST rise */
        ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS_BACKUP, /* 0x14 when floating INT rises high on cold boot */
    };
    esp_lcd_touch_handle_t touch = NULL;
    uint8_t touch_addr = 0;
    bool touch_ok = false;
    for (int attempt = 0; attempt < 3 && touch == NULL; ++attempt) {
        for (size_t i = 0; i < 2; ++i) {
            if (!probe_gt911_address(i2c_bus, kGt911Addrs[i])) {
                continue;
            }
            err = try_gt911_address(i2c_bus, kGt911Addrs[i], &touch);
            if (err == ESP_OK && touch != NULL) {
                touch_addr = kGt911Addrs[i];
                break;
            }
        }
        if (touch == NULL) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    if (err == ESP_OK && touch != NULL) {
        const esp_lv_adapter_touch_config_t touch_cfg = ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(disp, touch);
        if (esp_lv_adapter_register_touch(&touch_cfg) != NULL) {
            touch_ok = true;
        } else {
            ESP_LOGW(TAG, "GT911 touch registration failed");
        }
    } else {
        ESP_LOGW(TAG, "GT911 touch init failed at 0x5D/0x14: %s", esp_err_to_name(err));
    }

    err = esp_lv_adapter_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lv_adapter_start failed: %s", esp_err_to_name(err));
        return NULL;
    }

    (void)bsp_display_backlight_on();
    if (touch_ok) {
        ESP_LOGI(TAG, "1024x600 MIPI-DSI active, GT911 touch active @ 0x%02X (LVGL prio %d Core %d)", touch_addr,
                 DISPLAY_LVGL_TASK_PRIO, DISPLAY_LVGL_TASK_CORE);
    } else {
        ESP_LOGW(TAG, "1024x600 MIPI-DSI active, GT911 touch offline (LVGL prio %d Core %d)", DISPLAY_LVGL_TASK_PRIO,
                 DISPLAY_LVGL_TASK_CORE);
    }
    return disp;
}
