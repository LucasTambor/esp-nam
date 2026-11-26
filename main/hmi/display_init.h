#pragma once

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize 7-inch 1024x600 MIPI-DSI panel, GT911 touch (on shared BSP I2C),
 * and start esp_lvgl_adapter worker below real-time audio task priorities. */
lv_display_t *display_init(void);

#ifdef __cplusplus
}
#endif
