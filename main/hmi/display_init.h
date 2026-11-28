#pragma once

#include "esp_display_present_config.h"
#include "esp_err.h"
#include "esp_lcd_touch.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize 7-inch 1024x600 MIPI-DSI panel (RGB565, ESP_DISPLAY_PRESENT_MODE_AUTO -> TRIPLE_PARTIAL)
 * and decoupled 100 Hz GT911 logical touch mapper on shared BSP I2C1. */
esp_err_t display_init(esp_display_present_target_config_t *out_display, esp_lcd_touch_handle_t *out_touch);

/* Turn on LEDC PWM LCD backlight after the first GSP frame is prepared. */
void display_backlight_enable(void);

/* Stop the external GT911 touch polling producer cleanly from an application task before esp_gsp_stop(). */
void display_touch_stop(void);

#ifdef __cplusplus
}
#endif
