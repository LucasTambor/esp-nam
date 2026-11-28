#include "usb_audio.h"

#include "board_audio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "usb_audio";

/* Keep USB ISOC client & I/O pumps above LVGL (6) / workers (3) and strictly below audio_task (19). */
#define USB_LIB_TASK_PRIO  17
#define UAC_CLS_TASK_PRIO  17
#define UAC_IO_TASK_PRIO   16
#define UAC_MGR_TASK_PRIO  4

#define USB_LIB_STACK_SIZE 4096
#define UAC_CLS_STACK_SIZE 4096
#define UAC_IO_STACK_SIZE  6144
#define UAC_MGR_STACK_SIZE 6144

#if CONFIG_IDF_TARGET_ESP32P4
/* ESP32-P4 OTG_HS has 1,024 DFIFO lines (4 KiB); 896 lines gives 1,536 B RX + 1,536 B Periodic TX (> 1023 B FS MPS). */
#define OTG_RX_FIFO_LINES   384U
#define OTG_NPTX_FIFO_LINES 128U
#define OTG_PTX_FIFO_LINES  384U
#else
/* Full-Speed OTG controllers (e.g. ESP32-S3/S2) have 256 FIFO lines; use target defaults. */
#define OTG_RX_FIFO_LINES   0U
#define OTG_NPTX_FIFO_LINES 0U
#define OTG_PTX_FIFO_LINES  0U
#endif

static TaskHandle_t s_mgr_task = NULL;

static BaseType_t spawn_usb_task(TaskFunction_t fn, const char *name, uint32_t stack_bytes, UBaseType_t prio,
                                 TaskHandle_t *out_handle)
{
#if CONFIG_SPIRAM
    if (xTaskCreatePinnedToCoreWithCaps(fn, name, stack_bytes, NULL, prio, out_handle, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) == pdPASS) {
        return pdPASS;
    }
#endif
    return xTaskCreatePinnedToCore(fn, name, stack_bytes, NULL, prio, out_handle, 0);
}

static void notify_mgr_cb(void *ctx)
{
    (void)ctx;
    if (s_mgr_task != NULL) {
        xTaskNotifyGive(s_mgr_task);
    }
}

static void usb_lib_task(void *arg)
{
    (void)arg;
    while (1) {
        (void)uac_audio_poll_usb_host(portMAX_DELAY);
    }
}

static void uac_cls_task(void *arg)
{
    (void)arg;
    while (1) {
        if (uac_audio_poll_uac_client(portMAX_DELAY) == ESP_FAIL) {
            break;
        }
    }
    vTaskDelete(NULL);
}

static void uac2_cls_task(void *arg)
{
    (void)arg;
    while (1) {
        if (uac_audio_poll_uac2_client(portMAX_DELAY) == ESP_FAIL) {
            break;
        }
    }
    vTaskDelete(NULL);
}

static void uac_mgr_task(void *arg)
{
    (void)arg;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uac_audio_process_events();
    }
}

static void uac_rx_task(void *arg)
{
    (void)arg;
    while (1) {
        uac_audio_step_rx(pdMS_TO_TICKS(4));
    }
}

static void uac_tx_task(void *arg)
{
    (void)arg;
    while (1) {
        /* Paced by UAC_HOST_DEVICE_EVENT_TX_DONE (~2 ms); 20 ms timeout recovers if all URBs ever drain. */
        uac_audio_step_tx(pdMS_TO_TICKS(20));
    }
}

esp_err_t usb_audio_init(void)
{
    if (spawn_usb_task(uac_mgr_task, "uac_mgr", UAC_MGR_STACK_SIZE, UAC_MGR_TASK_PRIO, &s_mgr_task) != pdPASS) {
        ESP_LOGE(TAG, "uac_mgr task create failed");
        return ESP_ERR_NO_MEM;
    }

    const uac_audio_config_t cfg = {
        .sample_rate_hz = BOARD_AUDIO_SAMPLE_RATE_HZ,
        .driver_rx_buf_bytes = 3840U,
        .driver_tx_buf_bytes = 3840U,
        .rx_fifo_lines = OTG_RX_FIFO_LINES,
        .nptx_fifo_lines = OTG_NPTX_FIFO_LINES,
        .ptx_fifo_lines = OTG_PTX_FIFO_LINES,
        .event_notify_cb = notify_mgr_cb,
        .event_notify_ctx = NULL,
    };
    const esp_err_t err = uac_audio_init(&cfg);
    if (err != ESP_OK) {
        vTaskDelete(s_mgr_task);
        s_mgr_task = NULL;
        return err;
    }

    if (spawn_usb_task(usb_lib_task, "usb_lib", USB_LIB_STACK_SIZE, USB_LIB_TASK_PRIO, NULL) != pdPASS ||
        spawn_usb_task(uac_cls_task, "uac_cls", UAC_CLS_STACK_SIZE, UAC_CLS_TASK_PRIO, NULL) != pdPASS ||
        spawn_usb_task(uac2_cls_task, "uac2_cls", UAC_CLS_STACK_SIZE, UAC_CLS_TASK_PRIO, NULL) != pdPASS ||
        spawn_usb_task(uac_rx_task, "uac_rx", UAC_IO_STACK_SIZE, UAC_IO_TASK_PRIO, NULL) != pdPASS ||
        spawn_usb_task(uac_tx_task, "uac_tx", UAC_IO_STACK_SIZE, UAC_IO_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "USB audio worker task creation failed");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void usb_audio_get_status(uac_audio_status_t *out)
{
    uac_audio_get_status(out);
}

void usb_audio_set_routing_active(bool rx_routed, bool tx_routed)
{
    uac_audio_set_routing_active(rx_routed, tx_routed);
}

bool usb_audio_read_rx_f32(float *mono_out, size_t frames)
{
    return uac_audio_read_rx_f32(mono_out, frames);
}

void usb_audio_discard_rx(void)
{
    uac_audio_discard_rx();
}

void usb_audio_write_tx_f32(const float *mono_in, size_t frames)
{
    uac_audio_write_tx_f32(mono_in, frames);
}

void usb_audio_set_input_channel(int ch_1_based)
{
    uac_audio_set_input_channel(ch_1_based);
}

void usb_audio_set_output_volume(int vol_0_100)
{
    uac_audio_set_output_volume(vol_0_100);
}

void usb_audio_reset_stats(void)
{
    uac_audio_reset_stats();
}
