#pragma once

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Build the 1024x600 GATEWAY rack HMI shell (M2: header, left/right LED peak
 * meters, interactive Bypass button, and microSD status badge). */
void gateway_ui_init(lv_display_t *disp);

#ifdef __cplusplus
}
#endif
