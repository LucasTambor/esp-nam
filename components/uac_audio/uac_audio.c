#include "uac_audio.h"

#include "esp_log.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "usb/uac_host.h"
#include "usb/usb_host.h"

#include <inttypes.h>
#include <string.h>

static const char *TAG = "uac_audio";

#define UAC_AUDIO_EVT_QUEUE_CAP 16
#define UAC_AUDIO_FS_MAX_PACKET 1023U

typedef enum {
    UAC_EVT_DRIVER_RX_CONN = 0,
    UAC_EVT_DRIVER_TX_CONN,
    UAC_EVT_DEVICE_DISCONN,
    UAC_EVT_DEVICE_XFER_ERR,
} uac_evt_kind_t;

typedef struct {
    uac_evt_kind_t kind;
    uint8_t addr;
    uint8_t iface_num;
    uac_host_device_handle_t handle;
} uac_evt_item_t;

typedef struct {
    uac_host_device_handle_t handle;
    uac_audio_stream_info_t info;
} uac_slot_t;

static portMUX_TYPE s_spinlock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_mgr_mutex = NULL;
static uac_audio_config_t s_cfg = {0};
static bool s_initialized = false;

static uac_evt_item_t s_evt_ring[UAC_AUDIO_EVT_QUEUE_CAP];
static uint8_t s_evt_head = 0;
static uint8_t s_evt_tail = 0;
static uint8_t s_evt_count = 0;

static uac_slot_t s_rx = {0};
static uac_slot_t s_tx = {0};

static void push_event(const uac_evt_item_t *ev)
{
    bool pushed = false;
    portENTER_CRITICAL(&s_spinlock);
    if (s_evt_count < UAC_AUDIO_EVT_QUEUE_CAP) {
        s_evt_ring[s_evt_head] = *ev;
        s_evt_head = (uint8_t)((s_evt_head + 1U) % UAC_AUDIO_EVT_QUEUE_CAP);
        s_evt_count++;
        pushed = true;
    }
    portEXIT_CRITICAL(&s_spinlock);

    if (pushed && s_cfg.event_notify_cb != NULL) {
        s_cfg.event_notify_cb(s_cfg.event_notify_ctx);
    }
}

static bool pop_event(uac_evt_item_t *out)
{
    bool ok = false;
    portENTER_CRITICAL(&s_spinlock);
    if (s_evt_count > 0) {
        *out = s_evt_ring[s_evt_tail];
        s_evt_tail = (uint8_t)((s_evt_tail + 1U) % UAC_AUDIO_EVT_QUEUE_CAP);
        s_evt_count--;
        ok = true;
    }
    portEXIT_CRITICAL(&s_spinlock);
    return ok;
}

static void driver_event_cb(uint8_t addr, uint8_t iface_num, const uac_host_driver_event_t event, void *arg)
{
    (void)arg;
    uac_evt_item_t ev = {
        .addr = addr,
        .iface_num = iface_num,
        .handle = NULL,
    };
    if (event == UAC_HOST_DRIVER_EVENT_RX_CONNECTED) {
        ev.kind = UAC_EVT_DRIVER_RX_CONN;
        push_event(&ev);
    } else if (event == UAC_HOST_DRIVER_EVENT_TX_CONNECTED) {
        ev.kind = UAC_EVT_DRIVER_TX_CONN;
        push_event(&ev);
    }
}

static void device_event_cb(uac_host_device_handle_t uac_device_handle, const uac_host_device_event_t event, void *arg)
{
    (void)arg;
    if (event == UAC_HOST_DRIVER_EVENT_DISCONNECTED) {
        const uac_evt_item_t ev = {
            .kind = UAC_EVT_DEVICE_DISCONN,
            .addr = 0,
            .iface_num = 0,
            .handle = uac_device_handle,
        };
        push_event(&ev);
    } else if (event == UAC_HOST_DEVICE_EVENT_TRANSFER_ERROR) {
        const uac_evt_item_t ev = {
            .kind = UAC_EVT_DEVICE_XFER_ERR,
            .addr = 0,
            .iface_num = 0,
            .handle = uac_device_handle,
        };
        push_event(&ev);
    }
}

static void copy_wide_ascii(const wchar_t *wstr, char *dst, size_t dst_size)
{
    if (dst_size == 0) {
        return;
    }
    size_t out_i = 0;
    for (size_t i = 0; i < UAC_STR_DESC_MAX_LENGTH && wstr[i] != L'\0' && out_i + 1 < dst_size; ++i) {
        const wchar_t wc = wstr[i];
        dst[out_i++] = (wc >= 0x20 && wc < 0x7F) ? (char)wc : '?';
    }
    while (out_i > 0 && dst[out_i - 1] == ' ') {
        --out_i;
    }
    dst[out_i] = '\0';
}

static bool alt_supports_rate(const uac_host_dev_alt_param_t *alt, uint32_t rate_hz)
{
    if (alt->sample_freq_type > 0) {
        const int limit = alt->sample_freq_type < UAC_FREQ_NUM_MAX ? alt->sample_freq_type : UAC_FREQ_NUM_MAX;
        for (int i = 0; i < limit; ++i) {
            if (alt->sample_freq[i] == rate_hz) {
                return true;
            }
        }
        return false;
    }
    return alt->sample_freq_lower <= rate_hz && rate_hz <= alt->sample_freq_upper;
}

static int score_alt_format(const uac_host_dev_alt_param_t *alt, uint32_t target_rate_hz)
{
    if (alt->format != UAC_TYPE_I_PCM || alt->channels == 0 || alt->channels > 8) {
        return -1;
    }
    if (!alt_supports_rate(alt, target_rate_hz)) {
        return -1;
    }

    int bit_score = -1;
    if (alt->bit_resolution == 24 && alt->subframe_size == 3) {
        bit_score = 305;
    } else if (alt->bit_resolution == 24 && alt->subframe_size == 4) {
        bit_score = 300;
    } else if (alt->bit_resolution == 32 && alt->subframe_size == 4) {
        bit_score = 200;
    } else if (alt->bit_resolution == 16 && alt->subframe_size == 2) {
        bit_score = 100;
    } else {
        return -1;
    }

    const uint32_t frame_bytes = (uint32_t)alt->channels * alt->subframe_size;
    const uint32_t max_pkt = ((target_rate_hz + 999U) / 1000U) * frame_bytes;
    if (max_pkt == 0 || max_pkt > UAC_AUDIO_FS_MAX_PACKET) {
        return -1;
    }

    int ch_score = 0;
    if (alt->channels == 2) {
        ch_score = 20;
    } else if (alt->channels == 1) {
        ch_score = 15;
    } else {
        ch_score = 10 - (int)alt->channels;
    }
    return bit_score + ch_score;
}

static bool select_best_48k_alt(uac_host_device_handle_t handle, const uac_host_dev_info_t *dev_info,
                                uint32_t target_rate_hz, uint8_t *out_alt_idx, uac_host_dev_alt_param_t *out_alt)
{
    int best_score = -1;
    uint8_t best_ch = 0;
    uint8_t best_bits = 0;

    for (uint8_t alt_idx = 1; alt_idx <= dev_info->iface_alt_num; ++alt_idx) {
        uac_host_dev_alt_param_t p = {0};
        if (uac_host_get_device_alt_param(handle, alt_idx, &p) != ESP_OK) {
            continue;
        }
        const int score = score_alt_format(&p, target_rate_hz);
        if (score > best_score) {
            best_score = score;
            best_ch = p.channels;
            best_bits = p.bit_resolution;
        }
    }
    if (best_score < 0) {
        return false;
    }

    /* Match uac_host_device_start() behavior: select the first alt matching (channels, bit_resolution, rate). */
    for (uint8_t alt_idx = 1; alt_idx <= dev_info->iface_alt_num; ++alt_idx) {
        uac_host_dev_alt_param_t p = {0};
        if (uac_host_get_device_alt_param(handle, alt_idx, &p) != ESP_OK) {
            continue;
        }
        if (p.channels == best_ch && p.bit_resolution == best_bits && alt_supports_rate(&p, target_rate_hz) &&
            score_alt_format(&p, target_rate_hz) >= 0) {
            *out_alt_idx = alt_idx;
            *out_alt = p;
            return true;
        }
    }
    return false;
}

static void open_uac_slot(bool is_rx, uint8_t addr, uint8_t iface_num)
{
    uac_slot_t *slot = is_rx ? &s_rx : &s_tx;
    if (slot->handle != NULL) {
        ESP_LOGW(TAG, "UAC %s addr=%u iface=%u ignored (slot already active at addr=%u iface=%u)",
                 is_rx ? "RX" : "TX", addr, iface_num, slot->info.addr, slot->info.iface_num);
        return;
    }

    const uint32_t buf_bytes = is_rx ? s_cfg.driver_rx_buf_bytes : s_cfg.driver_tx_buf_bytes;
    const uac_host_device_config_t dev_cfg = {
        .addr = addr,
        .iface_num = iface_num,
        .buffer_size = buf_bytes,
        .buffer_threshold = buf_bytes / 4U,
        .callback = device_event_cb,
        .callback_arg = NULL,
    };

    uac_host_device_handle_t handle = NULL;
    const esp_err_t err = uac_host_device_open(&dev_cfg, &handle);
    if (err != ESP_OK || handle == NULL) {
        ESP_LOGW(TAG, "UAC %s open failed (addr=%u iface=%u): %s", is_rx ? "RX" : "TX", addr, iface_num,
                 esp_err_to_name(err));
        return;
    }

    uac_host_dev_info_t dev_info = {0};
    if (uac_host_get_device_info(handle, &dev_info) != ESP_OK) {
        ESP_LOGW(TAG, "UAC %s get_device_info failed (addr=%u iface=%u)", is_rx ? "RX" : "TX", addr, iface_num);
        (void)uac_host_device_close(handle);
        return;
    }

    uac_audio_stream_info_t snap = {0};
    snap.connected = true;
    snap.addr = addr;
    snap.iface_num = iface_num;
    snap.vid = dev_info.VID;
    snap.pid = dev_info.PID;
    copy_wide_ascii(dev_info.iProduct, snap.product, sizeof(snap.product));
    if (snap.product[0] == '\0') {
        copy_wide_ascii(dev_info.iManufacturer, snap.product, sizeof(snap.product));
    }
    if (snap.product[0] == '\0') {
        strncpy(snap.product, "UAC 1.0 Audio", sizeof(snap.product) - 1);
    }

    uint8_t alt_idx = 0;
    uac_host_dev_alt_param_t best_alt = {0};
    if (select_best_48k_alt(handle, &dev_info, s_cfg.sample_rate_hz, &alt_idx, &best_alt)) {
        snap.format_supported = true;
        snap.alt_setting = alt_idx;
        snap.sample_rate_hz = s_cfg.sample_rate_hz;
        snap.channels = best_alt.channels;
        snap.bit_resolution = best_alt.bit_resolution;
        snap.subframe_size = best_alt.subframe_size;
        ESP_LOGI(TAG, "UAC %s connected: \"%s\" (%04x:%04x) addr=%u iface=%u alt=%u -> %" PRIu32 " Hz, %u-bit/%uB, %uch",
                 is_rx ? "RX" : "TX", snap.product, snap.vid, snap.pid, addr, iface_num, alt_idx,
                 snap.sample_rate_hz, snap.bit_resolution, snap.subframe_size, snap.channels);
    } else {
        ESP_LOGW(TAG, "UAC %s connected: \"%s\" (%04x:%04x) addr=%u iface=%u has no %" PRIu32 " Hz 16/24/32-bit PCM alt",
                 is_rx ? "RX" : "TX", snap.product, snap.vid, snap.pid, addr, iface_num, s_cfg.sample_rate_hz);
    }

    portENTER_CRITICAL(&s_spinlock);
    slot->handle = handle;
    slot->info = snap;
    portEXIT_CRITICAL(&s_spinlock);
}

static void close_uac_handle(uac_host_device_handle_t handle)
{
    if (handle == NULL) {
        return;
    }
    const char *dir = NULL;
    uac_audio_stream_info_t old_info = {0};

    portENTER_CRITICAL(&s_spinlock);
    if (s_rx.handle == handle) {
        old_info = s_rx.info;
        memset(&s_rx, 0, sizeof(s_rx));
        dir = "RX";
    } else if (s_tx.handle == handle) {
        old_info = s_tx.info;
        memset(&s_tx, 0, sizeof(s_tx));
        dir = "TX";
    }
    portEXIT_CRITICAL(&s_spinlock);

    if (dir == NULL) {
        return;
    }

    for (int attempt = 0; attempt < 5; ++attempt) {
        const esp_err_t err = uac_host_device_close(handle);
        if (err == ESP_OK || err == ESP_ERR_INVALID_ARG || err == ESP_ERR_NOT_FOUND) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    ESP_LOGI(TAG, "UAC %s disconnected: \"%s\" (%04x:%04x) addr=%u iface=%u", dir, old_info.product, old_info.vid,
             old_info.pid, old_info.addr, old_info.iface_num);
}

esp_err_t uac_audio_init(const uac_audio_config_t *cfg)
{
    if (cfg == NULL || cfg->sample_rate_hz == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_initialized) {
        return ESP_OK;
    }

    s_mgr_mutex = xSemaphoreCreateMutex();
    if (s_mgr_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    s_cfg = *cfg;
    if (s_cfg.driver_rx_buf_bytes < 1024U) {
        s_cfg.driver_rx_buf_bytes = 4096U;
    }
    if (s_cfg.driver_tx_buf_bytes < 1024U) {
        s_cfg.driver_tx_buf_bytes = 4096U;
    }

    usb_host_config_t host_cfg = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LOWMED,
    };
    if (s_cfg.rx_fifo_lines > 0 && s_cfg.nptx_fifo_lines > 0) {
        host_cfg.fifo_settings_custom.rx_fifo_lines = s_cfg.rx_fifo_lines;
        host_cfg.fifo_settings_custom.nptx_fifo_lines = s_cfg.nptx_fifo_lines;
        host_cfg.fifo_settings_custom.ptx_fifo_lines = s_cfg.ptx_fifo_lines;
    }

    esp_err_t err = usb_host_install(&host_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install failed: %s", esp_err_to_name(err));
        return err;
    }

    const uac_host_driver_config_t uac_cfg = {
        .create_background_task = false,
        .task_priority = 0,
        .stack_size = 0,
        .core_id = tskNO_AFFINITY,
        .callback = driver_event_cb,
        .callback_arg = NULL,
    };
    err = uac_host_install(&uac_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uac_host_install failed: %s", esp_err_to_name(err));
        (void)usb_host_uninstall();
        return err;
    }

    portENTER_CRITICAL(&s_spinlock);
    s_initialized = true;
    portEXIT_CRITICAL(&s_spinlock);

    ESP_LOGI(TAG, "USB Host OTG_HS + UAC 1.0 ready (target %" PRIu32 " Hz, DFIFO rx=%" PRIu32 " nptx=%" PRIu32
                  " ptx=%" PRIu32 " lines)",
             s_cfg.sample_rate_hz, s_cfg.rx_fifo_lines, s_cfg.nptx_fifo_lines, s_cfg.ptx_fifo_lines);
    return ESP_OK;
}

esp_err_t uac_audio_poll_usb_host(TickType_t timeout)
{
    uint32_t event_flags = 0;
    const esp_err_t err = usb_host_lib_handle_events(timeout, &event_flags);
    if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
        (void)usb_host_device_free_all();
    }
    return err;
}

esp_err_t uac_audio_poll_uac_client(TickType_t timeout)
{
    return uac_host_handle_events(timeout);
}

void uac_audio_process_events(void)
{
    if (!s_initialized || s_mgr_mutex == NULL) {
        return;
    }
    xSemaphoreTake(s_mgr_mutex, portMAX_DELAY);
    uac_evt_item_t ev = {0};
    while (pop_event(&ev)) {
        switch (ev.kind) {
        case UAC_EVT_DRIVER_RX_CONN:
            open_uac_slot(true, ev.addr, ev.iface_num);
            break;
        case UAC_EVT_DRIVER_TX_CONN:
            open_uac_slot(false, ev.addr, ev.iface_num);
            break;
        case UAC_EVT_DEVICE_DISCONN:
            close_uac_handle(ev.handle);
            break;
        case UAC_EVT_DEVICE_XFER_ERR:
            ESP_LOGW(TAG, "UAC transfer error reported on handle %p", (void *)ev.handle);
            break;
        default:
            break;
        }
    }
    xSemaphoreGive(s_mgr_mutex);
}

void uac_audio_get_status(uac_audio_status_t *out)
{
    if (out == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_spinlock);
    out->initialized = s_initialized;
    out->rx = s_rx.info;
    out->tx = s_tx.info;
    portEXIT_CRITICAL(&s_spinlock);
}
