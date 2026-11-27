#include "hmi/display_init.h"

#include "bsp/display.h"
#include "bsp/esp-bsp.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_touch_gt911.h"
#include "esp_log.h"
#include "esp_lv_adapter.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

#include <string.h>

static const char *TAG = "display_init";

#define DISPLAY_DRAW_BUF_HEIGHT   14
/* Keep LVGL rendering above background workers (3..4) and strictly below USB/audio real-time tasks (16..22). */
#define DISPLAY_LVGL_TASK_PRIO    6
#define DISPLAY_LVGL_TASK_CORE    (-1)
#define DISPLAY_LVGL_STACK_SIZE   (12 * 1024)
#define DISPLAY_LVGL_MAX_DELAY_MS 10U
/* 40 kHz SCL ensures clean rise times across the 15-pin DSI FPC even when M144's 4.7 kOhm pull-ups are absent. */
#define DISPLAY_TOUCH_I2C_HZ      40000U
#define DISPLAY_TOUCH_POLL_MS     10U
#define DISPLAY_TOUCH_TASK_PRIO   6
#define DISPLAY_TOUCH_TASK_CORE   0
#define DISPLAY_TOUCH_STACK_SIZE  3072U

#define GT911_REG_STATUS          0x814EU
#define GT911_REG_POINT1          0x814FU

typedef struct {
    uint16_t x;
    uint16_t y;
    uint16_t tap_x;
    uint16_t tap_y;
    uint16_t strength;
    uint8_t track_id;
    bool pressed;
    bool unseen_press;
    bool tap_latch;
} gt911_async_state_t;

static esp_lcd_panel_io_handle_t s_touch_io = NULL;
static TaskHandle_t s_touch_task = NULL;
static portMUX_TYPE s_touch_lock = portMUX_INITIALIZER_UNLOCKED;
static gt911_async_state_t s_touch_state = {0};

static inline uint16_t mirror_clamp_coord(uint16_t raw, uint16_t limit)
{
    if (limit == 0) {
        return 0;
    }
    if (raw >= limit) {
        return 0;
    }
    const uint16_t m = limit - raw;
    return (m >= limit) ? (uint16_t)(limit - 1U) : m;
}

static void gt911_poll_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    uint8_t err_streak = 0;

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DISPLAY_TOUCH_POLL_MS));
        if (s_touch_io == NULL) {
            continue;
        }

        uint8_t status = 0;
        esp_err_t err = esp_lcd_panel_io_rx_param(s_touch_io, GT911_REG_STATUS, &status, 1);
        if (err != ESP_OK) {
            if (err_streak < 10U) {
                err_streak++;
            }
            if (err_streak >= 4U) {
                portENTER_CRITICAL(&s_touch_lock);
                s_touch_state.pressed = false;
                s_touch_state.unseen_press = false;
                s_touch_state.tap_latch = false;
                portEXIT_CRITICAL(&s_touch_lock);
            }
            continue;
        }
        err_streak = 0;

        /* Bit 7 == 0 means GT911 scan is still in progress: skip redundant 0x814E write and preserve contact state. */
        if ((status & 0x80U) == 0U) {
            continue;
        }

        const uint8_t count = status & 0x0FU;
        uint8_t pt[8] = {0};
        bool valid_point = false;
        if (count >= 1U && count <= 5U) {
            if (esp_lcd_panel_io_rx_param(s_touch_io, GT911_REG_POINT1, pt, sizeof(pt)) == ESP_OK) {
                valid_point = true;
            }
        }

        const uint8_t clear = 0;
        (void)esp_lcd_panel_io_tx_param(s_touch_io, GT911_REG_STATUS, &clear, 1);

        if (valid_point) {
            const uint16_t raw_x = (uint16_t)(((uint16_t)pt[2] << 8) | pt[1]);
            const uint16_t raw_y = (uint16_t)(((uint16_t)pt[4] << 8) | pt[3]);
            const uint16_t strength = (uint16_t)(((uint16_t)pt[6] << 8) | pt[5]);
            const uint16_t mx = mirror_clamp_coord(raw_x, BSP_LCD_H_RES);
            const uint16_t my = mirror_clamp_coord(raw_y, BSP_LCD_V_RES);

            portENTER_CRITICAL(&s_touch_lock);
            if (!s_touch_state.pressed) {
                s_touch_state.unseen_press = true;
            }
            s_touch_state.pressed = true;
            s_touch_state.x = mx;
            s_touch_state.y = my;
            s_touch_state.tap_x = mx;
            s_touch_state.tap_y = my;
            s_touch_state.strength = strength;
            s_touch_state.track_id = pt[0];
            portEXIT_CRITICAL(&s_touch_lock);
            (void)esp_lv_adapter_report_activity();
        } else {
            portENTER_CRITICAL(&s_touch_lock);
            if (s_touch_state.pressed && s_touch_state.unseen_press) {
                /* Preserve sub-frame tap so next LVGL read sees PRESSED followed by RELEASED. */
                s_touch_state.tap_latch = true;
                s_touch_state.unseen_press = false;
            }
            s_touch_state.pressed = false;
            portEXIT_CRITICAL(&s_touch_lock);
        }
    }
}

static esp_err_t gt911_custom_touch_read(esp_lcd_touch_handle_t tp, esp_lcd_touch_point_data_t *points, uint8_t *count,
                                         uint8_t max_count, void *user_ctx)
{
    (void)tp;
    (void)user_ctx;
    if (points == NULL || count == NULL || max_count == 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(points, 0, sizeof(esp_lcd_touch_point_data_t) * max_count);

    portENTER_CRITICAL(&s_touch_lock);
    if (s_touch_state.pressed) {
        s_touch_state.unseen_press = false;
        s_touch_state.tap_latch = false;
        points[0].x = s_touch_state.x;
        points[0].y = s_touch_state.y;
        points[0].strength = s_touch_state.strength;
        points[0].track_id = s_touch_state.track_id;
        *count = 1U;
    } else if (s_touch_state.tap_latch) {
        s_touch_state.tap_latch = false;
        s_touch_state.unseen_press = false;
        points[0].x = s_touch_state.tap_x;
        points[0].y = s_touch_state.tap_y;
        points[0].strength = s_touch_state.strength;
        points[0].track_id = s_touch_state.track_id;
        *count = 1U;
    } else {
        *count = 0U;
    }
    portEXIT_CRITICAL(&s_touch_lock);

    return ESP_OK;
}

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

static esp_err_t try_gt911_address(i2c_master_bus_handle_t bus, uint8_t dev_addr, esp_lcd_panel_io_handle_t *out_io,
                                   esp_lcd_touch_handle_t *out_touch)
{
    esp_lcd_panel_io_i2c_config_t io_cfg = ESP_LCD_TOUCH_IO_I2C_GT911_CONFIG();
    io_cfg.dev_addr = dev_addr;
    io_cfg.scl_speed_hz = DISPLAY_TOUCH_I2C_HZ;
    io_cfg.transaction_timeout_ms = 50;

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
    *out_io = io;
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
    adapter_cfg.task_max_delay_ms = DISPLAY_LVGL_MAX_DELAY_MS;
    adapter_cfg.stack_in_psram = true;

    err = esp_lv_adapter_init(&adapter_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lv_adapter_init failed: %s", esp_err_to_name(err));
        return NULL;
    }

    esp_lv_adapter_display_config_t disp_cfg = ESP_LV_ADAPTER_DISPLAY_MIPI_DEFAULT_CONFIG(
        handles.panel, handles.io, BSP_LCD_H_RES, BSP_LCD_V_RES, ESP_LV_ADAPTER_ROTATE_0);
    /* TRIPLE_PARTIAL allocates one 28 KiB L2MEM strip (14 rows) and uses all 3 PSRAM DPI buffers without VSync stall. */
    disp_cfg.tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_PARTIAL;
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
    esp_lcd_panel_io_handle_t touch_io = NULL;
    esp_lcd_touch_handle_t touch = NULL;
    lv_indev_t *touch_indev = NULL;
    uint8_t touch_addr = 0;
    bool touch_ok = false;
    for (int attempt = 0; attempt < 3 && touch == NULL; ++attempt) {
        for (size_t i = 0; i < 2; ++i) {
            if (!probe_gt911_address(i2c_bus, kGt911Addrs[i])) {
                continue;
            }
            err = try_gt911_address(i2c_bus, kGt911Addrs[i], &touch_io, &touch);
            if (err == ESP_OK && touch != NULL) {
                touch_addr = kGt911Addrs[i];
                break;
            }
        }
        if (touch == NULL) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    if (err == ESP_OK && touch != NULL && touch_io != NULL) {
        s_touch_io = touch_io;
        if (s_touch_task == NULL) {
            const uint32_t stack_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
            if (xTaskCreatePinnedToCoreWithCaps(gt911_poll_task, "gt911_poll", DISPLAY_TOUCH_STACK_SIZE, NULL,
                                                DISPLAY_TOUCH_TASK_PRIO, &s_touch_task, DISPLAY_TOUCH_TASK_CORE,
                                                stack_caps) != pdPASS) {
                (void)xTaskCreatePinnedToCore(gt911_poll_task, "gt911_poll", DISPLAY_TOUCH_STACK_SIZE, NULL,
                                              DISPLAY_TOUCH_TASK_PRIO, &s_touch_task, DISPLAY_TOUCH_TASK_CORE);
            }
        }

        esp_lv_adapter_touch_config_t touch_cfg = ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(disp, touch);
        if (s_touch_task != NULL) {
            touch_cfg.callbacks.custom_touch_read = gt911_custom_touch_read;
        }
        touch_indev = esp_lv_adapter_register_touch(&touch_cfg);
        if (touch_indev != NULL) {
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

    if (touch_indev != NULL && esp_lv_adapter_lock(-1) == ESP_OK) {
        lv_timer_t *read_timer = lv_indev_get_read_timer(touch_indev);
        if (read_timer != NULL) {
            lv_timer_set_period(read_timer, DISPLAY_TOUCH_POLL_MS);
        }
        esp_lv_adapter_unlock();
    }

    (void)bsp_display_backlight_on();
    if (touch_ok) {
        ESP_LOGI(TAG, "1024x600 MIPI-DSI TRIPLE_PARTIAL active, GT911 @ 0x%02X (%u Hz async, LVGL prio %d Core %d)",
                 touch_addr, 1000U / DISPLAY_TOUCH_POLL_MS, DISPLAY_LVGL_TASK_PRIO, DISPLAY_LVGL_TASK_CORE);
    } else {
        ESP_LOGW(TAG, "1024x600 MIPI-DSI TRIPLE_PARTIAL active, GT911 offline (LVGL prio %d Core %d)",
                 DISPLAY_LVGL_TASK_PRIO, DISPLAY_LVGL_TASK_CORE);
    }
    return disp;
}
