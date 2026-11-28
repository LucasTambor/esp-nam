#pragma once

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UAC2_MAX_ALT_SETTINGS 12
#define UAC2_STR_MAX_LEN      64

typedef struct uac2_iface *uac2_host_dev_handle_t;

typedef enum {
    UAC2_DRV_EVT_RX_CONNECTED = 0,
    UAC2_DRV_EVT_TX_CONNECTED,
} uac2_drv_event_t;

typedef enum {
    UAC2_DEV_EVT_RX_DONE = 0,
    UAC2_DEV_EVT_TX_DONE,
    UAC2_DEV_EVT_XFER_ERROR,
    UAC2_DEV_EVT_DISCONNECTED,
} uac2_dev_event_t;

typedef void (*uac2_drv_event_cb_t)(uint8_t addr, uint8_t iface_num, uac2_drv_event_t event, void *arg);
typedef void (*uac2_dev_event_cb_t)(uac2_host_dev_handle_t handle, uac2_dev_event_t event, void *arg);

typedef struct {
    uac2_drv_event_cb_t callback;
    void *callback_arg;
} uac2_host_driver_cfg_t;

typedef struct {
    uint8_t addr;
    uint8_t iface_num;
    uint32_t buffer_size;
    uac2_dev_event_cb_t callback;
    void *callback_arg;
} uac2_host_dev_cfg_t;

typedef struct {
    bool is_rx;
    bool high_speed;
    uint8_t addr;
    uint8_t iface_num;
    uint8_t alt_count;
    uint16_t vid;
    uint16_t pid;
    char product[UAC2_STR_MAX_LEN];
} uac2_dev_info_t;

typedef struct {
    uint8_t alt_setting;
    uint8_t channels;
    uint8_t subframe_size;
    uint8_t bit_resolution;
    uint8_t sync_type;
    bool has_feedback_ep;
    bool implicit_feedback;
    bool rate_48k_supported;
} uac2_alt_param_t;

esp_err_t uac2_host_install(const uac2_host_driver_cfg_t *cfg);
esp_err_t uac2_host_uninstall(void);
esp_err_t uac2_host_handle_events(TickType_t timeout);

/* Returns true if (addr, iface_num) is a UAC 2.0 AudioStreaming interface (bInterfaceProtocol == 0x20). */
bool uac2_host_is_uac2_iface(uint8_t addr, uint8_t iface_num);

esp_err_t uac2_host_device_open(const uac2_host_dev_cfg_t *cfg, uac2_host_dev_handle_t *out_handle);
esp_err_t uac2_host_device_close(uac2_host_dev_handle_t handle);

esp_err_t uac2_host_get_device_info(uac2_host_dev_handle_t handle, uac2_dev_info_t *out_info);
esp_err_t uac2_host_get_alt_param(uac2_host_dev_handle_t handle, uint8_t alt_idx_1_based,
                                  uint32_t target_rate_hz, uac2_alt_param_t *out_alt);

esp_err_t uac2_host_device_start(uac2_host_dev_handle_t handle, uint8_t alt_idx_1_based, uint32_t sample_rate_hz);
esp_err_t uac2_host_device_stop(uac2_host_dev_handle_t handle);

esp_err_t uac2_host_device_read(uac2_host_dev_handle_t handle, uint8_t *dst, uint32_t max_bytes,
                                uint32_t *out_bytes_read, TickType_t timeout);
esp_err_t uac2_host_device_write(uac2_host_dev_handle_t handle, const uint8_t *src, uint32_t len_bytes,
                                 TickType_t timeout);
bool uac2_host_tx_needs_data(uac2_host_dev_handle_t handle);

esp_err_t uac2_host_device_set_mute(uac2_host_dev_handle_t handle, bool mute);
esp_err_t uac2_host_device_set_volume(uac2_host_dev_handle_t handle, uint8_t vol_0_100);

/* Query whether a UAC 1.0 device handle's physical USB address is enumerated at High-Speed. */
bool uac2_host_is_addr_high_speed(uint8_t addr);

#ifdef __cplusplus
}
#endif
