#include "hmi/display_init.h"

#include "bsp/display.h"
#include "bsp/esp-bsp.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_touch_gt911.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

#include <stdatomic.h>
#include <string.h>

static const char *TAG = "display_init";

/* Single 14-row partition strip (1024 * 14 * 2 B = 28 KiB L2MEM) preserves internal DMA SRAM for nam_riscv + SDMMC. */
#define DISPLAY_DRAW_BUF_HEIGHT   14U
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
    uint8_t last_read_track_id;
    bool pressed;
    bool unseen_press;
    bool tap_latch;
} gt911_async_state_t;

static esp_lcd_panel_io_handle_t s_touch_io = NULL;
static TaskHandle_t s_touch_task = NULL;
static portMUX_TYPE s_touch_lock = portMUX_INITIALIZER_UNLOCKED;
static gt911_async_state_t s_touch_state = {0};
static atomic_bool s_touch_stop_req = false;
static atomic_bool s_touch_running = false;

static inline uint16_t mirror_clamp_coord(uint16_t raw, uint16_t limit)
{
    if (limit == 0U || raw >= limit) {
        return 0U;
    }
    const uint16_t m = (uint16_t)(limit - raw);
    return (m >= limit) ? (uint16_t)(limit - 1U) : m;
}

static void gt911_poll_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    uint8_t err_streak = 0U;

    while (!atomic_load_explicit(&s_touch_stop_req, memory_order_acquire)) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DISPLAY_TOUCH_POLL_MS));
        if (atomic_load_explicit(&s_touch_stop_req, memory_order_acquire)) {
            break;
        }
        if (s_touch_io == NULL) {
            continue;
        }

        uint8_t status = 0U;
        const esp_err_t err = esp_lcd_panel_io_rx_param(s_touch_io, GT911_REG_STATUS, &status, 1);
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
        err_streak = 0U;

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

        const uint8_t clear = 0U;
        (void)esp_lcd_panel_io_tx_param(s_touch_io, GT911_REG_STATUS, &clear, 1);

        if (valid_point) {
            const uint16_t raw_x = (uint16_t)(((uint16_t)pt[2] << 8) | pt[1]);
            const uint16_t raw_y = (uint16_t)(((uint16_t)pt[4] << 8) | pt[3]);
            const uint16_t strength = (uint16_t)(((uint16_t)pt[6] << 8) | pt[5]);
            /* BSP owns physical-to-logical 1024x600 coordinate mapping (Contract 4). */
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
        } else {
            portENTER_CRITICAL(&s_touch_lock);
            if (s_touch_state.pressed && s_touch_state.unseen_press) {
                /* Preserve sub-frame tap so next GSP poll observes PRESSED followed by RELEASED. */
                s_touch_state.tap_latch = true;
                s_touch_state.unseen_press = false;
            }
            s_touch_state.pressed = false;
            portEXIT_CRITICAL(&s_touch_lock);
        }
    }

    portENTER_CRITICAL(&s_touch_lock);
    s_touch_state.pressed = false;
    s_touch_state.unseen_press = false;
    s_touch_state.tap_latch = false;
    portEXIT_CRITICAL(&s_touch_lock);

    s_touch_task = NULL;
    atomic_store_explicit(&s_touch_running, false, memory_order_release);
    vTaskDelete(NULL);
}

static esp_err_t gt911_async_read_data(esp_lcd_touch_handle_t tp)
{
    (void)tp;
    return ESP_OK;
}

static bool gt911_async_get_xy(esp_lcd_touch_handle_t tp, uint16_t *x, uint16_t *y, uint16_t *strength,
                               uint8_t *point_num, uint8_t max_point_num)
{
    (void)tp;
    if (x == NULL || y == NULL || point_num == NULL || max_point_num == 0U) {
        return false;
    }

    bool touched = false;
    portENTER_CRITICAL(&s_touch_lock);
    if (s_touch_state.pressed) {
        s_touch_state.unseen_press = false;
        s_touch_state.tap_latch = false;
        x[0] = s_touch_state.x;
        y[0] = s_touch_state.y;
        if (strength != NULL) {
            strength[0] = s_touch_state.strength;
        }
        s_touch_state.last_read_track_id = s_touch_state.track_id;
        *point_num = 1U;
        touched = true;
    } else if (s_touch_state.tap_latch) {
        s_touch_state.tap_latch = false;
        s_touch_state.unseen_press = false;
        x[0] = s_touch_state.tap_x;
        y[0] = s_touch_state.tap_y;
        if (strength != NULL) {
            strength[0] = s_touch_state.strength;
        }
        s_touch_state.last_read_track_id = s_touch_state.track_id;
        *point_num = 1U;
        touched = true;
    } else {
        *point_num = 0U;
    }
    portEXIT_CRITICAL(&s_touch_lock);

    return touched;
}

static esp_err_t gt911_async_get_track_id(esp_lcd_touch_handle_t tp, uint8_t *track_id, uint8_t point_num)
{
    (void)tp;
    if (track_id == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (point_num > 0U) {
        portENTER_CRITICAL(&s_touch_lock);
        track_id[0] = s_touch_state.last_read_track_id;
        portEXIT_CRITICAL(&s_touch_lock);
    }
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
    uint8_t dummy = 0U;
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

    /* Leave flags.mirror_x/y = 0 because gt911_poll_task maps into logical 1024x600 coordinates directly. */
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
            .mirror_x = 0,
            .mirror_y = 0,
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

esp_err_t display_init(esp_display_present_target_config_t *out_display, esp_lcd_touch_handle_t *out_touch)
{
    if (out_display == NULL || out_touch == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(out_display, 0, sizeof(*out_display));
    *out_touch = NULL;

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
        return err;
    }

    *out_display = (esp_display_present_target_config_t){
        .hw = {
            .panel = handles.panel,
            .io = handles.io,
            .panel_type = ESP_DISPLAY_PRESENT_PANEL_MIPI_DSI,
            .input_pixel_format = ESP_DISPLAY_PRESENT_PIXEL_FORMAT_RGB565,
            .rotation = ESP_DISPLAY_PRESENT_ROTATE_0,
            .swap_bytes = false,
            .te_enabled = false,
            .te_sync = ESP_DISPLAY_PRESENT_TE_SYNC_DISABLED(),
        },
        .fb = {
            .mode = ESP_DISPLAY_PRESENT_MODE_AUTO,
        },
        .drawbuf = {
            .lines = DISPLAY_DRAW_BUF_HEIGHT,
            .buffers = 1U,
            .in_psram = false,
        },
    };

    ESP_ERROR_CHECK(bsp_i2c_init());
    i2c_master_bus_handle_t i2c_bus = bsp_i2c_get_handle();
    static const uint8_t kGt911Addrs[2] = {
        ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS,        /* 0x5D when INT strapped low at RST rise */
        ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS_BACKUP, /* 0x14 when floating INT rises high on cold boot */
    };
    esp_lcd_panel_io_handle_t touch_io = NULL;
    esp_lcd_touch_handle_t touch = NULL;
    uint8_t touch_addr = 0U;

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

    if (touch != NULL && touch_io != NULL) {
        s_touch_io = touch_io;
        atomic_store_explicit(&s_touch_stop_req, false, memory_order_relaxed);
        if (s_touch_task == NULL) {
            const uint32_t stack_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
            BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(
                gt911_poll_task, "gt911_poll", DISPLAY_TOUCH_STACK_SIZE, NULL,
                DISPLAY_TOUCH_TASK_PRIO, &s_touch_task, DISPLAY_TOUCH_TASK_CORE, stack_caps);
            if (ok != pdPASS) {
                ok = xTaskCreatePinnedToCore(
                    gt911_poll_task, "gt911_poll", DISPLAY_TOUCH_STACK_SIZE, NULL,
                    DISPLAY_TOUCH_TASK_PRIO, &s_touch_task, DISPLAY_TOUCH_TASK_CORE);
            }
            if (ok == pdPASS) {
                atomic_store_explicit(&s_touch_running, true, memory_order_release);
                touch->read_data = gt911_async_read_data;
                touch->get_xy = gt911_async_get_xy;
                touch->get_track_id = gt911_async_get_track_id;
            }
        }
        *out_touch = touch;
        ESP_LOGI(TAG, "1024x600 MIPI-DSI AUTO (TRIPLE_PARTIAL) ready, GT911 @ 0x%02X (%u Hz async)",
                 touch_addr, 1000U / DISPLAY_TOUCH_POLL_MS);
    } else {
        ESP_LOGW(TAG, "1024x600 MIPI-DSI AUTO (TRIPLE_PARTIAL) ready, GT911 offline (%s)",
                 esp_err_to_name(err));
    }

    return ESP_OK;
}

void display_backlight_enable(void)
{
    (void)bsp_display_backlight_on();
}

void display_touch_stop(void)
{
    if (!atomic_load_explicit(&s_touch_running, memory_order_acquire)) {
        return;
    }
    atomic_store_explicit(&s_touch_stop_req, true, memory_order_release);
    for (int i = 0; i < 50 && atomic_load_explicit(&s_touch_running, memory_order_acquire); ++i) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
