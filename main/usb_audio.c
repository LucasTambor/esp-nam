#include "usb_audio.h"

#include "board_audio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

static const char *TAG = "usb_audio";

/* Keep USB enumeration/control event tasks below audio_task (19) and nam_stage_b (22). */
#define USB_LIB_TASK_PRIO  6
#define UAC_CLS_TASK_PRIO  6
#define UAC_MGR_TASK_PRIO  4

#define USB_LIB_STACK_SIZE 4096
#define UAC_CLS_STACK_SIZE 4096
#define UAC_MGR_STACK_SIZE 6144

/* ESP32-P4 OTG_HS has 1,024 DFIFO lines (4 KiB); 896 lines gives 1,536 B RX + 1,536 B Periodic TX (> 1023 B FS MPS). */
#define OTG_HS_RX_FIFO_LINES   384U
#define OTG_HS_NPTX_FIFO_LINES 128U
#define OTG_HS_PTX_FIFO_LINES  384U

static TaskHandle_t s_mgr_task = NULL;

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

static void uac_mgr_task(void *arg)
{
    (void)arg;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uac_audio_process_events();
    }
}

esp_err_t usb_audio_init(void)
{
    const uint32_t stack_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    if (xTaskCreatePinnedToCoreWithCaps(uac_mgr_task, "uac_mgr", UAC_MGR_STACK_SIZE, NULL, UAC_MGR_TASK_PRIO,
                                        &s_mgr_task, 0, stack_caps) != pdPASS) {
        ESP_LOGE(TAG, "uac_mgr task create failed");
        return ESP_ERR_NO_MEM;
    }

    const uac_audio_config_t cfg = {
        .sample_rate_hz = BOARD_AUDIO_SAMPLE_RATE_HZ,
        .driver_rx_buf_bytes = 4096U,
        .driver_tx_buf_bytes = 4096U,
        .rx_fifo_lines = OTG_HS_RX_FIFO_LINES,
        .nptx_fifo_lines = OTG_HS_NPTX_FIFO_LINES,
        .ptx_fifo_lines = OTG_HS_PTX_FIFO_LINES,
        .event_notify_cb = notify_mgr_cb,
        .event_notify_ctx = NULL,
    };
    const esp_err_t err = uac_audio_init(&cfg);
    if (err != ESP_OK) {
        vTaskDelete(s_mgr_task);
        s_mgr_task = NULL;
        return err;
    }

    if (xTaskCreatePinnedToCoreWithCaps(usb_lib_task, "usb_lib", USB_LIB_STACK_SIZE, NULL, USB_LIB_TASK_PRIO, NULL, 0,
                                        stack_caps) != pdPASS) {
        ESP_LOGE(TAG, "usb_lib task create failed");
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreatePinnedToCoreWithCaps(uac_cls_task, "uac_cls", UAC_CLS_STACK_SIZE, NULL, UAC_CLS_TASK_PRIO, NULL, 0,
                                        stack_caps) != pdPASS) {
        ESP_LOGE(TAG, "uac_cls task create failed");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void usb_audio_get_status(uac_audio_status_t *out)
{
    uac_audio_get_status(out);
}
