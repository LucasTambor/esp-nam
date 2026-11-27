#pragma once

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Build the 1024x600 ESP-NAM rack HMI. */
void ui_init(lv_display_t *disp);

#ifdef __cplusplus
}
#endif
