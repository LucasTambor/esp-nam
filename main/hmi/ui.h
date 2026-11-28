#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize MIPI-DSI presenter + GT911 touch, start ESP-GSP 1024x600 RGB565 bundle,
 * and spawn the non-blocking hmi_worker application task. */
esp_err_t ui_start(void);

/* Stop external producers (hmi_worker, gt911_poll, meter Canvases), flush, and stop ESP-GSP
 * from an application task (Contract 3). */
esp_err_t ui_stop(void);

#ifdef __cplusplus
}
#endif
