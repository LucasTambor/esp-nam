#include "uac2_host_priv.h"

#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "usb/usb_helpers.h"
#include "usb/usb_host.h"
#include "usb/usb_types_ch9.h"

#include <inttypes.h>
#include <math.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include <sys/queue.h>

static const char *TAG = "uac2_host";

/* UAC 2.0 Class / Subclass / Protocol / Descriptor constants (Audio20 final.pdf Appendix A) */
#define UAC2_SUBCLASS_AUDIOCONTROL   0x01U
#define UAC2_SUBCLASS_AUDIOSTREAMING 0x02U
#define UAC2_PROTOCOL_V2             0x20U

#define UAC2_CS_INTERFACE 0x24U
#define UAC2_CS_ENDPOINT  0x25U

#define UAC2_AC_HEADER               0x01U
#define UAC2_AC_INPUT_TERMINAL       0x02U
#define UAC2_AC_OUTPUT_TERMINAL      0x03U
#define UAC2_AC_MIXER_UNIT           0x04U
#define UAC2_AC_SELECTOR_UNIT        0x05U
#define UAC2_AC_FEATURE_UNIT         0x06U
#define UAC2_AC_EFFECT_UNIT          0x07U
#define UAC2_AC_PROCESSING_UNIT      0x08U
#define UAC2_AC_EXTENSION_UNIT       0x09U
#define UAC2_AC_CLOCK_SOURCE         0x0AU
#define UAC2_AC_CLOCK_SELECTOR       0x0BU
#define UAC2_AC_CLOCK_MULTIPLIER     0x0CU
#define UAC2_AC_SAMPLE_RATE_CONV     0x0DU

#define UAC2_AS_GENERAL     0x01U
#define UAC2_AS_FORMAT_TYPE 0x02U
#define UAC2_FORMAT_TYPE_I  0x01U
#define UAC2_BMFMT_PCM      (1UL << 0)

#define UAC2_REQ_CUR   0x01U
#define UAC2_REQ_RANGE 0x02U

#define UAC2_CS_SAM_FREQ_CONTROL  0x01U
#define UAC2_CS_CLK_VALID_CONTROL 0x02U
#define UAC2_CX_CLOCK_SEL_CONTROL 0x01U
#define UAC2_CM_NUMERATOR_CONTROL 0x01U
#define UAC2_CM_DENOM_CONTROL     0x02U
#define UAC2_FU_MUTE_CONTROL      0x01U
#define UAC2_FU_VOLUME_CONTROL    0x02U

#define UAC2_CTRL_READ_MASK  0x01U
#define UAC2_CTRL_WRITE_MASK 0x02U

#define UAC2_CTRL_BUF_MAX_DATA 256U
#define UAC2_CTRL_TIMEOUT_MS   2000U
#define UAC2_DATA_NUM_URBS     3U
#define UAC2_FB_NUM_URBS       2U
#define UAC2_HCD_MAX_MPS       1536U
#define UAC2_HCD_MAX_ISOC_QTDS 61U

typedef enum {
    UAC2_STATE_IDLE = 0,
    UAC2_STATE_ACTIVE,
    UAC2_STATE_CLOSING,
    UAC2_STATE_DISCONNECTED,
} uac2_iface_state_t;

typedef struct uac2_device {
    STAILQ_ENTRY(uac2_device) entry;
    usb_device_handle_t dev_hdl;
    uint8_t addr;
    bool high_speed;
    volatile bool gone;
    uint8_t opened_cnt;
    uint16_t vid;
    uint16_t pid;
    uint8_t max_pkt0;
    uint8_t ctrl_iface_num;
    uint8_t fn_first_iface;
    uint8_t fn_iface_end;
    uint8_t *cs_ac_copy;
    uint16_t cs_ac_len;
    SemaphoreHandle_t ctrl_mutex;
    SemaphoreHandle_t ctrl_done;
    usb_transfer_t *ctrl_xfer;
    volatile bool ctrl_in_flight;
    uint32_t configured_rate_hz;
    uint8_t configured_clk_id;
    atomic_uint_fast32_t implicit_rx_q16; /* Q16.16 frames per 1ms (FS) or 125us (HS) observed on RX */
    char product[UAC2_STR_MAX_LEN];
} uac2_device_t;

typedef struct {
    uint8_t alt_setting;
    uint8_t terminal_link;
    uint8_t channels;
    uint8_t subframe_size;
    uint8_t bit_resolution;
    uint8_t ep_addr;
    uint16_t ep_mps;
    uint8_t ep_bInterval;
    uint8_t sync_type;
    bool implicit_fb;
    uint8_t fb_ep_addr;
    uint16_t fb_ep_mps;
    uint8_t fb_bInterval;
    uint8_t feature_unit_id;
    uint16_t vol_wr_map;
    uint16_t vol_rd_map;
    uint16_t mute_wr_map;
} uac2_parsed_alt_t;

struct uac2_iface {
    STAILQ_ENTRY(uac2_iface) entry;
    uac2_device_t *parent;
    SemaphoreHandle_t state_mutex;
    SemaphoreHandle_t rb_mutex;
    volatile uac2_iface_state_t state;
    bool is_rx;
    uint8_t iface_num;
    uint8_t alt_count;
    uac2_parsed_alt_t alts[UAC2_MAX_ALT_SETTINGS];
    uint8_t active_alt_idx;
    bool iface_claimed;

    uint32_t sample_rate_hz;
    uint32_t frame_bytes;
    uint32_t interval_units;
    uint32_t pkts_per_urb;
    uint32_t nom_pkt_frames_q16;
    uint32_t min_pkt_frames_q16;
    uint32_t max_pkt_frames_q16;
    atomic_uint_fast32_t fb_pkt_frames_q16;
    uint32_t tx_frac_q16;
    uint32_t max_urb_bytes;

    usb_transfer_t *data_urbs[UAC2_DATA_NUM_URBS];
    bool data_urb_free[UAC2_DATA_NUM_URBS];
    usb_transfer_t *fb_urbs[UAC2_FB_NUM_URBS];
    atomic_int inflight_urbs;

    RingbufHandle_t ringbuf;
    uint32_t cfg_buf_bytes;
    uint32_t rb_size;
    uint32_t rb_threshold;

    bool vol_range_valid;
    int16_t vol_min_db256;
    int16_t vol_max_db256;
    uint16_t vol_res_db256;

    uac2_dev_event_cb_t cb;
    void *cb_arg;
};

typedef struct {
    usb_host_client_handle_t client_hdl;
    SemaphoreHandle_t dev_open_mutex;
    uac2_drv_event_cb_t drv_cb;
    void *drv_cb_arg;
    volatile bool stopping;
    STAILQ_HEAD(uac2_dev_list, uac2_device) devices;
    STAILQ_HEAD(uac2_iface_list, uac2_iface) ifaces;
} uac2_driver_t;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uac2_driver_t *s_drv = NULL;

static inline uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static inline bool desc_byte_writable(const void *ptr)
{
#if CONFIG_IDF_TARGET_LINUX
    (void)ptr;
    return true;
#else
    return esp_ptr_in_dram(ptr) || esp_ptr_in_diram_dram(ptr)
#if CONFIG_SPIRAM
           || esp_ptr_external_ram(ptr)
#endif
        ;
#endif
}

static void copy_usb_str_ascii(const usb_str_desc_t *str, char *dst, size_t dst_len)
{
    if (dst == NULL || dst_len == 0) {
        return;
    }
    dst[0] = '\0';
    if (str == NULL || str->bLength <= USB_STR_DESC_SIZE) {
        return;
    }
    const size_t chars = (size_t)(str->bLength - USB_STR_DESC_SIZE) / 2U;
    size_t out_i = 0;
    for (size_t i = 0; i < chars && out_i + 1U < dst_len; ++i) {
        const uint16_t wc = str->wData[i];
        if (wc == 0) {
            break;
        }
        dst[out_i++] = (wc >= 0x20U && wc < 0x7FU) ? (char)wc : '?';
    }
    while (out_i > 0 && dst[out_i - 1U] == ' ') {
        --out_i;
    }
    dst[out_i] = '\0';
}

static size_t rb_get_waiting(RingbufHandle_t rb)
{
    if (rb == NULL) {
        return 0;
    }
    size_t waiting = 0;
    vRingbufferGetInfo(rb, NULL, NULL, NULL, NULL, &waiting);
    return waiting;
}

static void rb_flush_all(RingbufHandle_t rb)
{
    if (rb == NULL) {
        return;
    }
    for (int pass = 0; pass < 2; ++pass) {
        size_t waiting = rb_get_waiting(rb);
        if (waiting == 0) {
            break;
        }
        size_t got = 0;
        uint8_t *p = (uint8_t *)xRingbufferReceiveUpTo(rb, &got, 0, waiting);
        if (p != NULL) {
            vRingbufferReturnItem(rb, p);
        }
    }
}

static esp_err_t rb_pop_bytes(RingbufHandle_t rb, uint8_t *dst, size_t req_bytes, size_t *out_read, TickType_t wait_ticks)
{
    *out_read = 0;
    if (rb == NULL || dst == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (req_bytes == 0) {
        return ESP_OK;
    }
    size_t total = 0;
    const TickType_t t0 = xTaskGetTickCount();
    while (total < req_bytes) {
        TickType_t rem = 0;
        if (wait_ticks == portMAX_DELAY) {
            rem = portMAX_DELAY;
        } else {
            const TickType_t el = xTaskGetTickCount() - t0;
            rem = (el < wait_ticks) ? (wait_ticks - el) : 0;
        }
        size_t chunk = 0;
        uint8_t *p = (uint8_t *)xRingbufferReceiveUpTo(rb, &chunk, rem, req_bytes - total);
        if (p == NULL || chunk == 0) {
            if (p != NULL) {
                vRingbufferReturnItem(rb, p);
            }
            break;
        }
        memcpy(dst + total, p, chunk);
        vRingbufferReturnItem(rb, p);
        total += chunk;
    }
    if (total == 0) {
        return ESP_ERR_TIMEOUT;
    }
    *out_read = total;
    return ESP_OK;
}

static uac2_device_t *find_uac2_dev_by_addr(uint8_t addr)
{
    if (s_drv == NULL) {
        return NULL;
    }
    uac2_device_t *dev = NULL;
    portENTER_CRITICAL(&s_lock);
    STAILQ_FOREACH(dev, &s_drv->devices, entry) {
        if (dev->addr == addr) {
            portEXIT_CRITICAL(&s_lock);
            return dev;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return NULL;
}

static bool is_iface_registered(uac2_host_dev_handle_t h)
{
    if (s_drv == NULL || h == NULL) {
        return false;
    }
    struct uac2_iface *it = NULL;
    portENTER_CRITICAL(&s_lock);
    STAILQ_FOREACH(it, &s_drv->ifaces, entry) {
        if (it == h) {
            portEXIT_CRITICAL(&s_lock);
            return true;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return false;
}

/*--------------------------------------------------------------------
 * EP0 Control Transfers (with MPS rounding on IN to prevent DWC2 Babble)
 *--------------------------------------------------------------------*/
static void ctrl_xfer_cb(usb_transfer_t *xfer)
{
    uac2_device_t *dev = (uac2_device_t *)xfer->context;
    if (dev != NULL) {
        dev->ctrl_in_flight = false;
        xSemaphoreGive(dev->ctrl_done);
    }
}

static esp_err_t uac2_ctrl_xfer(uac2_device_t *dev, uint8_t bmReqType, uint8_t bRequest,
                                uint16_t wValue, uint16_t wIndex, void *data, uint16_t wLength,
                                uint16_t *out_actual)
{
    if (dev == NULL || dev->gone || dev->ctrl_xfer == NULL || wLength > UAC2_CTRL_BUF_MAX_DATA) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(dev->ctrl_mutex, pdMS_TO_TICKS(UAC2_CTRL_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    if (dev->gone || dev->ctrl_in_flight) {
        xSemaphoreGive(dev->ctrl_mutex);
        return ESP_ERR_INVALID_STATE;
    }

    usb_transfer_t *xfer = dev->ctrl_xfer;
    usb_setup_packet_t *setup = (usb_setup_packet_t *)xfer->data_buffer;
    setup->bmRequestType = bmReqType;
    setup->bRequest = bRequest;
    setup->wValue = wValue;
    setup->wIndex = wIndex;
    setup->wLength = wLength;

    const bool is_in = (bmReqType & USB_BM_REQUEST_TYPE_DIR_IN) != 0;
    if (!is_in && wLength > 0 && data != NULL) {
        memcpy(xfer->data_buffer + USB_SETUP_PACKET_SIZE, data, wLength);
    }

    const int mps0 = dev->max_pkt0 > 0 ? dev->max_pkt0 : 64;
    const int data_stage_len = is_in ? usb_round_up_to_mps(wLength, mps0) : (int)wLength;
    xfer->device_handle = dev->dev_hdl;
    xfer->bEndpointAddress = 0;
    xfer->callback = ctrl_xfer_cb;
    xfer->context = dev;
    xfer->timeout_ms = UAC2_CTRL_TIMEOUT_MS;
    xfer->num_bytes = USB_SETUP_PACKET_SIZE + data_stage_len;

    (void)xSemaphoreTake(dev->ctrl_done, 0);
    dev->ctrl_in_flight = true;

    esp_err_t err = usb_host_transfer_submit_control(s_drv->client_hdl, xfer);
    if (err != ESP_OK) {
        dev->ctrl_in_flight = false;
        xSemaphoreGive(dev->ctrl_mutex);
        return err;
    }

    if (xSemaphoreTake(dev->ctrl_done, pdMS_TO_TICKS(UAC2_CTRL_TIMEOUT_MS + 100U)) != pdTRUE) {
        ESP_LOGW(TAG, "EP0 control transfer timeout (req=0x%02x val=0x%04x idx=0x%04x)", bRequest, wValue, wIndex);
        (void)usb_host_endpoint_halt(dev->dev_hdl, 0);
        (void)usb_host_endpoint_flush(dev->dev_hdl, 0);
        (void)usb_host_endpoint_clear(dev->dev_hdl, 0);
        (void)xSemaphoreTake(dev->ctrl_done, pdMS_TO_TICKS(50));
        dev->ctrl_in_flight = false;
        xSemaphoreGive(dev->ctrl_mutex);
        return ESP_ERR_TIMEOUT;
    }

    if (xfer->status != USB_TRANSFER_STATUS_COMPLETED) {
        xSemaphoreGive(dev->ctrl_mutex);
        return (xfer->status == USB_TRANSFER_STATUS_STALL) ? ESP_ERR_NOT_SUPPORTED : ESP_ERR_INVALID_RESPONSE;
    }

    const int payload = xfer->actual_num_bytes >= USB_SETUP_PACKET_SIZE
                            ? (xfer->actual_num_bytes - USB_SETUP_PACKET_SIZE)
                            : 0;
    if (is_in && payload > 0 && data != NULL) {
        const uint16_t to_copy = (uint16_t)payload < wLength ? (uint16_t)payload : wLength;
        memcpy(data, xfer->data_buffer + USB_SETUP_PACKET_SIZE, to_copy);
        if (out_actual != NULL) {
            *out_actual = to_copy;
        }
    } else if (out_actual != NULL) {
        *out_actual = (uint16_t)payload;
    }

    xSemaphoreGive(dev->ctrl_mutex);
    return ESP_OK;
}

static esp_err_t uac2_set_interface(uac2_device_t *dev, uint8_t iface_num, uint8_t alt_setting)
{
    return uac2_ctrl_xfer(dev,
                          USB_BM_REQUEST_TYPE_DIR_OUT | USB_BM_REQUEST_TYPE_TYPE_STANDARD |
                              USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                          USB_B_REQUEST_SET_INTERFACE, alt_setting, iface_num, NULL, 0, NULL);
}

/*--------------------------------------------------------------------
 * UAC 2.0 AudioControl Graph Helpers (Terminals, Clocks, Feature Units)
 *--------------------------------------------------------------------*/
static const uint8_t *find_ac_entity(const uac2_device_t *dev, uint8_t entity_id)
{
    if (dev == NULL || dev->cs_ac_copy == NULL || dev->cs_ac_len < 9 || entity_id == 0) {
        return NULL;
    }
    uint16_t off = dev->cs_ac_copy[0]; /* skip AC_HEADER */
    while (off + 4U <= dev->cs_ac_len) {
        const uint8_t len = dev->cs_ac_copy[off];
        if (len < 4U || off + len > dev->cs_ac_len) {
            break;
        }
        if (dev->cs_ac_copy[off + 1U] == UAC2_CS_INTERFACE && dev->cs_ac_copy[off + 3U] == entity_id) {
            return &dev->cs_ac_copy[off];
        }
        off = (uint16_t)(off + len);
    }
    return NULL;
}

static uint8_t find_terminal_clock_and_channels(const uac2_device_t *dev, uint8_t terminal_id, uint8_t *out_channels)
{
    const uint8_t *ent = find_ac_entity(dev, terminal_id);
    if (ent == NULL) {
        return 0;
    }
    const uint8_t subtype = ent[2];
    if (subtype == UAC2_AC_INPUT_TERMINAL && ent[0] >= 17U) {
        if (out_channels != NULL && *out_channels == 0) {
            *out_channels = ent[8];
        }
        return ent[7]; /* bCSourceID */
    }
    if (subtype == UAC2_AC_OUTPUT_TERMINAL && ent[0] >= 12U) {
        if (out_channels != NULL && *out_channels == 0) {
            /* Trace upstream to Input Terminal if AS_GENERAL omitted channel count */
            const uint8_t *src = find_ac_entity(dev, ent[7]);
            if (src != NULL && src[2] == UAC2_AC_INPUT_TERMINAL && src[0] >= 17U) {
                *out_channels = src[8];
            }
        }
        return ent[8]; /* bCSourceID */
    }
    return 0;
}

static const uint8_t *find_linked_feature_unit(const uac2_device_t *dev, uint8_t terminal_id, bool is_tx)
{
    if (dev == NULL || dev->cs_ac_copy == NULL || terminal_id == 0) {
        return NULL;
    }
    uint8_t cur_id = terminal_id;
    for (int hop = 0; hop < 8 && cur_id != 0; ++hop) {
        if (is_tx) {
            /* Walk forward from USB Streaming Input Terminal: find entity whose bSourceID == cur_id */
            uint8_t next_id = 0;
            uint16_t off = dev->cs_ac_copy[0];
            while (off + 5U <= dev->cs_ac_len) {
                const uint8_t len = dev->cs_ac_copy[off];
                if (len < 5U || off + len > dev->cs_ac_len) {
                    break;
                }
                const uint8_t *d = &dev->cs_ac_copy[off];
                const uint8_t st = d[2];
                if (st == UAC2_AC_FEATURE_UNIT && len >= 10U && d[4] == cur_id) {
                    return d;
                }
                if ((st == UAC2_AC_EFFECT_UNIT || st == UAC2_AC_SAMPLE_RATE_CONV) && d[4] == cur_id) {
                    next_id = d[3];
                    break;
                }
                if ((st == UAC2_AC_MIXER_UNIT || st == UAC2_AC_SELECTOR_UNIT ||
                     st == UAC2_AC_PROCESSING_UNIT || st == UAC2_AC_EXTENSION_UNIT) && len >= 6U) {
                    const uint8_t pins = d[4];
                    for (uint8_t p = 0; p < pins && (5U + p) < len; ++p) {
                        if (d[5U + p] == cur_id) {
                            next_id = d[3];
                            break;
                        }
                    }
                    if (next_id != 0) {
                        break;
                    }
                }
                off = (uint16_t)(off + len);
            }
            cur_id = next_id;
        } else {
            /* Walk backward from USB Streaming Output Terminal via bSourceID */
            const uint8_t *d = find_ac_entity(dev, cur_id);
            if (d == NULL) {
                break;
            }
            const uint8_t st = d[2];
            if (st == UAC2_AC_FEATURE_UNIT && d[0] >= 10U) {
                return d;
            }
            if (st == UAC2_AC_OUTPUT_TERMINAL && d[0] >= 12U) {
                cur_id = d[7];
            } else if ((st == UAC2_AC_EFFECT_UNIT || st == UAC2_AC_SAMPLE_RATE_CONV) && d[0] >= 5U) {
                cur_id = d[4];
            } else if ((st == UAC2_AC_MIXER_UNIT || st == UAC2_AC_SELECTOR_UNIT ||
                        st == UAC2_AC_PROCESSING_UNIT || st == UAC2_AC_EXTENSION_UNIT) &&
                       d[0] >= 6U && d[4] >= 1U) {
                cur_id = d[5];
            } else {
                break;
            }
        }
    }
    return NULL;
}

static bool clock_source_supports_rate(uac2_device_t *dev, const uint8_t *clk_src_desc, uint32_t rate_hz)
{
    if (clk_src_desc == NULL || clk_src_desc[0] < 8U) {
        return false;
    }
    const uint8_t clk_id = clk_src_desc[3];
    const uint8_t sam_ctrl = clk_src_desc[5] & 0x03U;
    const uint16_t wIndex = (uint16_t)(((uint16_t)clk_id << 8) | dev->ctrl_iface_num);

    if (sam_ctrl & UAC2_CTRL_READ_MASK) {
        uint8_t rbuf[UAC2_CTRL_BUF_MAX_DATA] = {0};
        uint16_t got = 0;
        if (uac2_ctrl_xfer(dev,
                           USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                               USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                           UAC2_REQ_RANGE, (uint16_t)(UAC2_CS_SAM_FREQ_CONTROL << 8), wIndex,
                           rbuf, sizeof(rbuf), &got) == ESP_OK &&
            got >= 14U) {
            const uint16_t n_sub = rd_le16(rbuf);
            const uint16_t max_sub = (uint16_t)((got - 2U) / 12U);
            const uint16_t count = n_sub < max_sub ? n_sub : max_sub;
            for (uint16_t i = 0; i < count; ++i) {
                const uint8_t *sr = rbuf + 2U + i * 12U;
                const uint32_t dmin = rd_le32(sr + 0U);
                const uint32_t dmax = rd_le32(sr + 4U);
                const uint32_t dres = rd_le32(sr + 8U);
                if (rate_hz >= dmin && rate_hz <= dmax) {
                    if (dres == 0U || ((rate_hz - dmin) % dres) == 0U) {
                        return true;
                    }
                }
            }
            return false;
        }

        uint8_t cbuf[4] = {0};
        if (uac2_ctrl_xfer(dev,
                           USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                               USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                           UAC2_REQ_CUR, (uint16_t)(UAC2_CS_SAM_FREQ_CONTROL << 8), wIndex,
                           cbuf, sizeof(cbuf), &got) == ESP_OK &&
            got == 4U) {
            return rd_le32(cbuf) == rate_hz;
        }
    }
    return false;
}

static bool resolve_and_configure_clock(uac2_device_t *dev, uint8_t start_clk_id, uint32_t target_rate_hz,
                                        bool apply_changes, uint8_t *out_clk_src_id)
{
    uint8_t clk_id = start_clk_id;
    uint32_t mul_num = 1U;
    uint32_t mul_den = 1U;

    for (int hop = 0; hop < 8 && clk_id != 0; ++hop) {
        const uint8_t *d = find_ac_entity(dev, clk_id);
        if (d == NULL) {
            return false;
        }
        const uint8_t st = d[2];
        if (st == UAC2_AC_CLOCK_MULTIPLIER && d[0] >= 7U) {
            const uint8_t ctrl = d[5];
            const uint16_t wIndex = (uint16_t)(((uint16_t)clk_id << 8) | dev->ctrl_iface_num);
            uint8_t b2[2] = {0};
            uint16_t got = 0;
            if ((ctrl & 0x03U) & UAC2_CTRL_READ_MASK) {
                if (uac2_ctrl_xfer(dev,
                                   USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                       USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                                   UAC2_REQ_CUR, (uint16_t)(UAC2_CM_NUMERATOR_CONTROL << 8), wIndex,
                                   b2, 2, &got) == ESP_OK &&
                    got == 2U && rd_le16(b2) > 0) {
                    mul_num *= rd_le16(b2);
                }
            }
            if (((ctrl >> 2) & 0x03U) & UAC2_CTRL_READ_MASK) {
                if (uac2_ctrl_xfer(dev,
                                   USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                       USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                                   UAC2_REQ_CUR, (uint16_t)(UAC2_CM_DENOM_CONTROL << 8), wIndex,
                                   b2, 2, &got) == ESP_OK &&
                    got == 2U && rd_le16(b2) > 0) {
                    mul_den *= rd_le16(b2);
                }
            }
            clk_id = d[4];
            continue;
        }

        if (st == UAC2_AC_CLOCK_SELECTOR && d[0] >= 8U) {
            const uint8_t pins = d[4];
            if (pins == 0 || d[0] < (uint8_t)(7U + pins)) {
                return false;
            }
            const uint8_t sel_ctrl = d[5U + pins] & 0x03U;
            const uint16_t wIndex = (uint16_t)(((uint16_t)clk_id << 8) | dev->ctrl_iface_num);
            uint8_t cur_pin = 1U;
            uint16_t got = 0;
            if (sel_ctrl & UAC2_CTRL_READ_MASK) {
                uint8_t pb = 1U;
                if (uac2_ctrl_xfer(dev,
                                   USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                       USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                                   UAC2_REQ_CUR, (uint16_t)(UAC2_CX_CLOCK_SEL_CONTROL << 8), wIndex,
                                   &pb, 1, &got) == ESP_OK &&
                    got == 1U && pb >= 1U && pb <= pins) {
                    cur_pin = pb;
                }
            }

            /* Try active pin first, then remaining pins if writable */
            for (uint8_t pass = 0; pass < pins; ++pass) {
                const uint8_t pin = (uint8_t)(((cur_pin - 1U + pass) % pins) + 1U);
                if (pin != cur_pin && !(sel_ctrl & UAC2_CTRL_WRITE_MASK)) {
                    continue;
                }
                const uint8_t cand_id = d[4U + pin];
                uint8_t resolved = 0;
                const uint64_t scaled_rate = ((uint64_t)target_rate_hz * mul_den) / mul_num;
                if (resolve_and_configure_clock(dev, cand_id, (uint32_t)scaled_rate, false, &resolved)) {
                    if (apply_changes && pin != cur_pin && (sel_ctrl & UAC2_CTRL_WRITE_MASK)) {
                        uint8_t set_pin = pin;
                        (void)uac2_ctrl_xfer(dev,
                                             USB_BM_REQUEST_TYPE_DIR_OUT | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                                 USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                                             UAC2_REQ_CUR, (uint16_t)(UAC2_CX_CLOCK_SEL_CONTROL << 8), wIndex,
                                             &set_pin, 1, NULL);
                    }
                    return resolve_and_configure_clock(dev, cand_id, (uint32_t)scaled_rate, apply_changes,
                                                       out_clk_src_id);
                }
            }
            return false;
        }

        if (st == UAC2_AC_CLOCK_SOURCE && d[0] >= 8U) {
            const uint64_t base_rate = ((uint64_t)target_rate_hz * mul_den) / mul_num;
            if (!clock_source_supports_rate(dev, d, (uint32_t)base_rate)) {
                return false;
            }
            if (out_clk_src_id != NULL) {
                *out_clk_src_id = clk_id;
            }
            if (!apply_changes) {
                return true;
            }

            /* Avoid disturbing a sibling stream already running on the same shared Clock Source. */
            if (dev->configured_clk_id == clk_id && dev->configured_rate_hz == (uint32_t)base_rate) {
                return true;
            }

            const uint8_t sam_ctrl = d[5] & 0x03U;
            const uint8_t val_ctrl = (d[5] >> 2) & 0x03U;
            const uint16_t wIndex = (uint16_t)(((uint16_t)clk_id << 8) | dev->ctrl_iface_num);

            if (sam_ctrl & UAC2_CTRL_WRITE_MASK) {
                uint8_t sbuf[4];
                wr_le32(sbuf, (uint32_t)base_rate);
                const esp_err_t serr = uac2_ctrl_xfer(dev,
                                                      USB_BM_REQUEST_TYPE_DIR_OUT | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                                          USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                                                      UAC2_REQ_CUR, (uint16_t)(UAC2_CS_SAM_FREQ_CONTROL << 8),
                                                      wIndex, sbuf, sizeof(sbuf), NULL);
                if (serr != ESP_OK) {
                    ESP_LOGE(TAG, "Clock Source 0x%02x SET_CUR(%" PRIu32 ") failed: %s",
                             clk_id, (uint32_t)base_rate, esp_err_to_name(serr));
                    return false;
                }
            }

            if (sam_ctrl & UAC2_CTRL_READ_MASK) {
                uint8_t rbuf[4] = {0};
                uint16_t got = 0;
                if (uac2_ctrl_xfer(dev,
                                   USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                       USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                                   UAC2_REQ_CUR, (uint16_t)(UAC2_CS_SAM_FREQ_CONTROL << 8),
                                   wIndex, rbuf, sizeof(rbuf), &got) == ESP_OK &&
                    got == 4U) {
                    const uint32_t rb_hz = rd_le32(rbuf);
                    if (rb_hz != (uint32_t)base_rate) {
                        ESP_LOGW(TAG, "Clock Source 0x%02x readback %" PRIu32 " Hz (expected %" PRIu32 " Hz)",
                                 clk_id, rb_hz, (uint32_t)base_rate);
                    }
                }
            }

            if (val_ctrl & UAC2_CTRL_READ_MASK) {
                for (int poll = 0; poll < 5; ++poll) {
                    uint8_t valid = 0;
                    uint16_t got = 0;
                    if (uac2_ctrl_xfer(dev,
                                       USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                           USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                                       UAC2_REQ_CUR, (uint16_t)(UAC2_CS_CLK_VALID_CONTROL << 8),
                                       wIndex, &valid, 1, &got) == ESP_OK &&
                        got == 1U && valid != 0U) {
                        break;
                    }
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
            }

            dev->configured_clk_id = clk_id;
            dev->configured_rate_hz = (uint32_t)base_rate;
            return true;
        }

        return false;
    }
    return false;
}

/*--------------------------------------------------------------------
 * Isochronous Data & Feedback URB Callbacks
 *--------------------------------------------------------------------*/
static void fb_urb_done_cb(usb_transfer_t *xfer)
{
    struct uac2_iface *iface = (struct uac2_iface *)xfer->context;
    if (iface == NULL) {
        return;
    }

    if (iface->state == UAC2_STATE_ACTIVE && xfer->status == USB_TRANSFER_STATUS_COMPLETED &&
        xfer->num_isoc_packets >= 1) {
        const usb_isoc_packet_desc_t *pkt = &xfer->isoc_packet_desc[0];
        if (pkt->status == USB_TRANSFER_STATUS_COMPLETED && pkt->actual_num_bytes >= 3) {
            uint64_t q16 = 0;
            if (iface->parent->high_speed && pkt->actual_num_bytes >= 4) {
                /* USB 2.0 5.12.4.2: HS explicit feedback is Q16.16 samples per 125 us microframe. */
                const uint32_t raw = rd_le32(xfer->data_buffer);
                q16 = (uint64_t)raw * iface->interval_units;
                /* Accept devices that already pre-multiplied by interval_units if raw matches nom directly. */
                if ((q16 < iface->min_pkt_frames_q16 || q16 > iface->max_pkt_frames_q16) &&
                    raw >= iface->min_pkt_frames_q16 && raw <= iface->max_pkt_frames_q16) {
                    q16 = raw;
                }
            } else if (!iface->parent->high_speed && pkt->actual_num_bytes == 3) {
                /* FS explicit feedback is Q10.14 samples per 1 ms frame. */
                const uint32_t raw24 = (uint32_t)xfer->data_buffer[0] |
                                       ((uint32_t)xfer->data_buffer[1] << 8) |
                                       ((uint32_t)xfer->data_buffer[2] << 16);
                q16 = ((uint64_t)raw24 << 2) * iface->interval_units;
            } else if (!iface->parent->high_speed && pkt->actual_num_bytes >= 4) {
                /* Windows-oriented FS UAC2 devices sometimes send Q16.16 in 4 bytes. */
                const uint32_t raw32 = rd_le32(xfer->data_buffer);
                q16 = (uint64_t)raw32 * iface->interval_units;
            }

            if (q16 >= iface->min_pkt_frames_q16 && q16 <= iface->max_pkt_frames_q16) {
                atomic_store_explicit(&iface->fb_pkt_frames_q16, (uint32_t)q16, memory_order_relaxed);
            }
        }

        if (usb_host_transfer_submit(xfer) == ESP_OK) {
            return;
        }
    }

    atomic_fetch_sub(&iface->inflight_urbs, 1);
}

static void rx_urb_done_cb(usb_transfer_t *xfer)
{
    struct uac2_iface *iface = (struct uac2_iface *)xfer->context;
    if (iface == NULL) {
        return;
    }

    if (iface->state == UAC2_STATE_ACTIVE && xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        uint32_t total_frames = 0;
        uint32_t good_pkts = 0;
        int offset = 0;
        for (int i = 0; i < xfer->num_isoc_packets; ++i) {
            const int req = xfer->isoc_packet_desc[i].num_bytes;
            const int act = xfer->isoc_packet_desc[i].actual_num_bytes;
            if (xfer->isoc_packet_desc[i].status == USB_TRANSFER_STATUS_COMPLETED && act > 0 && act <= req) {
                (void)xRingbufferSend(iface->ringbuf, xfer->data_buffer + offset, (size_t)act, 0);
                if (iface->frame_bytes > 0) {
                    total_frames += (uint32_t)act / iface->frame_bytes;
                    good_pkts++;
                }
            }
            offset += req;
        }

        /* Publish smoothed per-(micro)frame capture rate for sibling async TX implicit feedback. */
        if (good_pkts > 0 && iface->interval_units > 0 && iface->parent != NULL) {
            const uint32_t unit_q16 =
                (uint32_t)(((uint64_t)total_frames << 16) / ((uint64_t)good_pkts * iface->interval_units));
            const uint32_t prev =
                (uint32_t)atomic_load_explicit(&iface->parent->implicit_rx_q16, memory_order_relaxed);
            const uint32_t ema = (prev == 0U) ? unit_q16 : (uint32_t)(((uint64_t)prev * 7U + unit_q16) >> 3);
            atomic_store_explicit(&iface->parent->implicit_rx_q16, ema, memory_order_relaxed);
        }

        if (usb_host_transfer_submit(xfer) == ESP_OK) {
            if (rb_get_waiting(iface->ringbuf) >= iface->rb_threshold && iface->cb != NULL) {
                iface->cb(iface, UAC2_DEV_EVT_RX_DONE, iface->cb_arg);
            }
            return;
        }
    } else if (iface->state == UAC2_STATE_ACTIVE &&
               xfer->status != USB_TRANSFER_STATUS_NO_DEVICE &&
               xfer->status != USB_TRANSFER_STATUS_CANCELED) {
        if (iface->cb != NULL) {
            iface->cb(iface, UAC2_DEV_EVT_XFER_ERROR, iface->cb_arg);
        }
    }

    atomic_fetch_sub(&iface->inflight_urbs, 1);
}

static uint32_t prepare_tx_urb_packets(struct uac2_iface *iface, usb_transfer_t *xfer)
{
    uint32_t step_q16 = (uint32_t)atomic_load_explicit(&iface->fb_pkt_frames_q16, memory_order_relaxed);
    const uac2_parsed_alt_t *alt = &iface->alts[iface->active_alt_idx];

    /* If async OUT has no explicit feedback endpoint, follow companion RX implicit feedback if running. */
    if (alt->fb_ep_addr == 0 && alt->sync_type == 1U && iface->parent != NULL) {
        const uint32_t rx_unit_q16 =
            (uint32_t)atomic_load_explicit(&iface->parent->implicit_rx_q16, memory_order_relaxed);
        if (rx_unit_q16 > 0) {
            const uint64_t cand = (uint64_t)rx_unit_q16 * iface->interval_units;
            if (cand >= iface->min_pkt_frames_q16 && cand <= iface->max_pkt_frames_q16) {
                step_q16 = (uint32_t)cand;
            }
        }
    }

    if (step_q16 < iface->min_pkt_frames_q16 || step_q16 > iface->max_pkt_frames_q16) {
        step_q16 = iface->nom_pkt_frames_q16;
    }

    uint32_t total_bytes = 0;
    for (uint32_t i = 0; i < iface->pkts_per_urb; ++i) {
        const uint32_t acc = iface->tx_frac_q16 + step_q16;
        uint32_t frames = acc >> 16;
        iface->tx_frac_q16 = acc & 0xFFFFU;
        uint32_t pbytes = frames * iface->frame_bytes;
        if (pbytes > alt->ep_mps) {
            pbytes = (alt->ep_mps / iface->frame_bytes) * iface->frame_bytes;
        }
        xfer->isoc_packet_desc[i].num_bytes = (int)pbytes;
        total_bytes += pbytes;
    }
    xfer->num_bytes = (int)total_bytes;
    return total_bytes;
}

static bool try_submit_tx_urb(struct uac2_iface *iface, uint32_t urb_idx)
{
    usb_transfer_t *xfer = iface->data_urbs[urb_idx];
    if (xfer == NULL || iface->state != UAC2_STATE_ACTIVE) {
        return false;
    }

    xSemaphoreTake(iface->rb_mutex, portMAX_DELAY);
    const uint32_t saved_frac = iface->tx_frac_q16;
    const uint32_t urb_bytes = prepare_tx_urb_packets(iface, xfer);
    const size_t avail = rb_get_waiting(iface->ringbuf);

    if (urb_bytes > 0 && avail >= urb_bytes) {
        size_t got = 0;
        (void)rb_pop_bytes(iface->ringbuf, xfer->data_buffer, urb_bytes, &got, 0);
        if (got < urb_bytes) {
            memset(xfer->data_buffer + got, 0, urb_bytes - got);
        }
        const size_t rem = rb_get_waiting(iface->ringbuf);
        xSemaphoreGive(iface->rb_mutex);

        atomic_fetch_add(&iface->inflight_urbs, 1);
        if (usb_host_transfer_submit(xfer) == ESP_OK) {
            if (rem <= iface->rb_threshold && iface->cb != NULL) {
                iface->cb(iface, UAC2_DEV_EVT_TX_DONE, iface->cb_arg);
            }
            return true;
        }
        atomic_fetch_sub(&iface->inflight_urbs, 1);
        return false;
    }

    iface->tx_frac_q16 = saved_frac;
    xSemaphoreGive(iface->rb_mutex);
    return false;
}

static void tx_urb_done_cb(usb_transfer_t *xfer)
{
    struct uac2_iface *iface = (struct uac2_iface *)xfer->context;
    if (iface == NULL) {
        return;
    }

    atomic_fetch_sub(&iface->inflight_urbs, 1);

    int urb_idx = -1;
    for (int i = 0; i < (int)UAC2_DATA_NUM_URBS; ++i) {
        if (iface->data_urbs[i] == xfer) {
            urb_idx = i;
            break;
        }
    }
    if (urb_idx < 0) {
        return;
    }

    if (iface->state == UAC2_STATE_ACTIVE && xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        if (try_submit_tx_urb(iface, (uint32_t)urb_idx)) {
            return;
        }
        portENTER_CRITICAL(&s_lock);
        iface->data_urb_free[urb_idx] = true;
        portEXIT_CRITICAL(&s_lock);
        if (iface->cb != NULL) {
            iface->cb(iface, UAC2_DEV_EVT_TX_DONE, iface->cb_arg);
        }
        return;
    }

    portENTER_CRITICAL(&s_lock);
    iface->data_urb_free[urb_idx] = true;
    portEXIT_CRITICAL(&s_lock);

    if (iface->state == UAC2_STATE_ACTIVE &&
        xfer->status != USB_TRANSFER_STATUS_NO_DEVICE &&
        xfer->status != USB_TRANSFER_STATUS_CANCELED &&
        iface->cb != NULL) {
        iface->cb(iface, UAC2_DEV_EVT_XFER_ERROR, iface->cb_arg);
    }
}

/*--------------------------------------------------------------------
 * Descriptor Discovery & Device / Interface Lifecycle
 *--------------------------------------------------------------------*/
static bool locate_uac2_function(const usb_config_desc_t *cfg_desc, uint8_t *out_ctrl_iface,
                                 uint8_t *out_first_iface, uint8_t *out_end_iface,
                                 const uint8_t **out_cs_ac, uint16_t *out_cs_ac_len)
{
    const uint16_t total_len = cfg_desc->wTotalLength;
    int off = 0;
    const usb_standard_desc_t *cur = (const usb_standard_desc_t *)cfg_desc;

    uint8_t iad_first = 0;
    uint8_t iad_end = 0xFFU;
    bool have_iad = false;

    while ((cur = usb_parse_next_descriptor(cur, total_len, &off)) != NULL) {
        if (!have_iad && cur->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE_ASSOCIATION &&
            cur->bLength >= sizeof(usb_iad_desc_t)) {
            const usb_iad_desc_t *iad = (const usb_iad_desc_t *)cur;
            if (iad->bFunctionClass == USB_CLASS_AUDIO && iad->bFunctionProtocol == UAC2_PROTOCOL_V2 &&
                iad->bInterfaceCount >= 2U) {
                iad_first = iad->bFirstInterface;
                iad_end = (uint8_t)(iad->bFirstInterface + iad->bInterfaceCount);
                have_iad = true;
            }
            continue;
        }

        if (cur->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE &&
            cur->bLength >= sizeof(usb_intf_desc_t)) {
            const usb_intf_desc_t *itf = (const usb_intf_desc_t *)cur;
            if (have_iad && (itf->bInterfaceNumber < iad_first || itf->bInterfaceNumber >= iad_end)) {
                continue;
            }
            if (itf->bInterfaceClass == USB_CLASS_AUDIO &&
                itf->bInterfaceSubClass == UAC2_SUBCLASS_AUDIOCONTROL &&
                itf->bInterfaceProtocol == UAC2_PROTOCOL_V2) {
                int cs_off = off;
                const usb_standard_desc_t *cs = usb_parse_next_descriptor(cur, total_len, &cs_off);
                if (cs != NULL && cs->bDescriptorType == UAC2_CS_INTERFACE && cs->bLength >= 9U) {
                    const uint8_t *b = (const uint8_t *)cs;
                    if (b[2] == UAC2_AC_HEADER && rd_le16(&b[3]) == 0x0200U) {
                        const uint16_t wTotal = rd_le16(&b[6]);
                        const size_t rem = total_len - (size_t)cs_off;
                        if (wTotal >= 9U && wTotal <= rem) {
                            *out_ctrl_iface = itf->bInterfaceNumber;
                            *out_first_iface = have_iad ? iad_first : itf->bInterfaceNumber;
                            *out_end_iface = have_iad ? iad_end : 0xFFU;
                            *out_cs_ac = b;
                            *out_cs_ac_len = wTotal;
                            return true;
                        }
                    }
                }
            }
        }
    }
    return false;
}

static void on_new_usb_device(uint8_t addr)
{
    if (s_drv == NULL || s_drv->drv_cb == NULL) {
        return;
    }

    xSemaphoreTake(s_drv->dev_open_mutex, portMAX_DELAY);
    usb_device_handle_t dev_hdl = NULL;
    if (usb_host_device_open(s_drv->client_hdl, addr, &dev_hdl) != ESP_OK) {
        xSemaphoreGive(s_drv->dev_open_mutex);
        return;
    }

    usb_device_info_t dinfo = {0};
    const usb_config_desc_t *cfg_desc = NULL;
    const bool ok_info = (usb_host_device_info(dev_hdl, &dinfo) == ESP_OK) &&
                         (dinfo.speed != USB_SPEED_LOW) &&
                         (usb_host_get_active_config_descriptor(dev_hdl, &cfg_desc) == ESP_OK) &&
                         (cfg_desc != NULL);

    uint8_t rx_ifaces[8] = {0};
    uint8_t tx_ifaces[8] = {0};
    uint8_t rx_cnt = 0;
    uint8_t tx_cnt = 0;

    if (ok_info) {
        uint8_t ctrl_itf = 0;
        uint8_t first_itf = 0;
        uint8_t end_itf = 0xFFU;
        const uint8_t *cs_ac = NULL;
        uint16_t cs_ac_len = 0;

        if (locate_uac2_function(cfg_desc, &ctrl_itf, &first_itf, &end_itf, &cs_ac, &cs_ac_len)) {
            const uint16_t total_len = cfg_desc->wTotalLength;
            int off = 0;
            const usb_standard_desc_t *cur = (const usb_standard_desc_t *)cfg_desc;
            int last_notified_iface = -1;

            while ((cur = usb_parse_next_descriptor(cur, total_len, &off)) != NULL) {
                if (cur->bDescriptorType != USB_B_DESCRIPTOR_TYPE_INTERFACE ||
                    cur->bLength < sizeof(usb_intf_desc_t)) {
                    continue;
                }
                const usb_intf_desc_t *itf = (const usb_intf_desc_t *)cur;
                if (itf->bInterfaceNumber < first_itf) {
                    continue;
                }
                if (end_itf != 0xFFU && itf->bInterfaceNumber >= end_itf) {
                    break;
                }
                if (itf->bInterfaceNumber != ctrl_itf &&
                    (itf->bInterfaceClass != USB_CLASS_AUDIO ||
                     itf->bInterfaceSubClass != UAC2_SUBCLASS_AUDIOSTREAMING ||
                     itf->bInterfaceProtocol != UAC2_PROTOCOL_V2)) {
                    if (end_itf == 0xFFU && itf->bInterfaceNumber > ctrl_itf) {
                        break;
                    }
                    continue;
                }
                if (itf->bInterfaceSubClass != UAC2_SUBCLASS_AUDIOSTREAMING ||
                    itf->bAlternateSetting == 0 ||
                    itf->bNumEndpoints == 0 ||
                    (int)itf->bInterfaceNumber == last_notified_iface) {
                    continue;
                }

                for (uint8_t ep_i = 0; ep_i < itf->bNumEndpoints; ++ep_i) {
                    int ep_off = off;
                    const usb_ep_desc_t *ep =
                        usb_parse_endpoint_descriptor_by_index(itf, ep_i, total_len, &ep_off);
                    if (ep != NULL && USB_EP_DESC_GET_XFERTYPE(ep) == USB_TRANSFER_TYPE_ISOCHRONOUS &&
                        USB_EP_DESC_GET_USAGETYPE(ep) != 1U) {
                        if (USB_EP_DESC_GET_EP_DIR(ep)) {
                            if (rx_cnt < sizeof(rx_ifaces)) {
                                rx_ifaces[rx_cnt++] = itf->bInterfaceNumber;
                            }
                        } else {
                            if (tx_cnt < sizeof(tx_ifaces)) {
                                tx_ifaces[tx_cnt++] = itf->bInterfaceNumber;
                            }
                        }
                        last_notified_iface = itf->bInterfaceNumber;
                        break;
                    }
                }
            }
        }
    }

    (void)usb_host_device_close(s_drv->client_hdl, dev_hdl);
    xSemaphoreGive(s_drv->dev_open_mutex);

    for (uint8_t i = 0; i < tx_cnt; ++i) {
        s_drv->drv_cb(addr, tx_ifaces[i], UAC2_DRV_EVT_TX_CONNECTED, s_drv->drv_cb_arg);
    }
    for (uint8_t i = 0; i < rx_cnt; ++i) {
        s_drv->drv_cb(addr, rx_ifaces[i], UAC2_DRV_EVT_RX_CONNECTED, s_drv->drv_cb_arg);
    }
}

static void on_usb_device_gone(usb_device_handle_t dev_hdl)
{
    if (s_drv == NULL) {
        return;
    }

    struct uac2_iface *notify_list[8] = {0};
    size_t notify_cnt = 0;

    portENTER_CRITICAL(&s_lock);
    uac2_device_t *dev = NULL;
    STAILQ_FOREACH(dev, &s_drv->devices, entry) {
        if (dev->dev_hdl == dev_hdl) {
            dev->gone = true;
            break;
        }
    }
    if (dev != NULL) {
        struct uac2_iface *it = NULL;
        STAILQ_FOREACH(it, &s_drv->ifaces, entry) {
            if (it->parent == dev && notify_cnt < 8U) {
                it->state = UAC2_STATE_DISCONNECTED;
                notify_list[notify_cnt++] = it;
            }
        }
    }
    portEXIT_CRITICAL(&s_lock);

    for (size_t i = 0; i < notify_cnt; ++i) {
        if (notify_list[i]->cb != NULL) {
            notify_list[i]->cb(notify_list[i], UAC2_DEV_EVT_DISCONNECTED, notify_list[i]->cb_arg);
        }
    }
}

static void uac2_client_event_cb(const usb_host_client_event_msg_t *event_msg, void *arg)
{
    (void)arg;
    if (event_msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        on_new_usb_device(event_msg->new_dev.address);
    } else if (event_msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        on_usb_device_gone(event_msg->dev_gone.dev_hdl);
    }
}

static void destroy_uac2_device(uac2_device_t *dev)
{
    if (dev == NULL) {
        return;
    }
    for (int wait_i = 0; wait_i < 30 && dev->ctrl_in_flight; ++wait_i) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (dev->ctrl_xfer != NULL) {
        (void)usb_host_transfer_free(dev->ctrl_xfer);
    }
    if (dev->ctrl_done != NULL) {
        vSemaphoreDelete(dev->ctrl_done);
    }
    if (dev->ctrl_mutex != NULL) {
        vSemaphoreDelete(dev->ctrl_mutex);
    }
    free(dev->cs_ac_copy);
    free(dev);
}

static esp_err_t acquire_uac2_device(uint8_t addr, uac2_device_t **out_dev)
{
    *out_dev = NULL;
    xSemaphoreTake(s_drv->dev_open_mutex, portMAX_DELAY);

    uac2_device_t *existing = find_uac2_dev_by_addr(addr);
    if (existing != NULL) {
        if (existing->gone) {
            xSemaphoreGive(s_drv->dev_open_mutex);
            return ESP_ERR_INVALID_STATE;
        }
        portENTER_CRITICAL(&s_lock);
        existing->opened_cnt++;
        portEXIT_CRITICAL(&s_lock);
        *out_dev = existing;
        xSemaphoreGive(s_drv->dev_open_mutex);
        return ESP_OK;
    }

    usb_device_handle_t dev_hdl = NULL;
    esp_err_t err = usb_host_device_open(s_drv->client_hdl, addr, &dev_hdl);
    if (err != ESP_OK) {
        xSemaphoreGive(s_drv->dev_open_mutex);
        return err;
    }

    const usb_device_desc_t *dev_desc = NULL;
    const usb_config_desc_t *cfg_desc = NULL;
    usb_device_info_t dinfo = {0};
    if (usb_host_get_device_descriptor(dev_hdl, &dev_desc) != ESP_OK ||
        usb_host_get_active_config_descriptor(dev_hdl, &cfg_desc) != ESP_OK ||
        usb_host_device_info(dev_hdl, &dinfo) != ESP_OK ||
        dinfo.speed == USB_SPEED_LOW) {
        (void)usb_host_device_close(s_drv->client_hdl, dev_hdl);
        xSemaphoreGive(s_drv->dev_open_mutex);
        return ESP_ERR_NOT_SUPPORTED;
    }

    uint8_t ctrl_itf = 0;
    uint8_t first_itf = 0;
    uint8_t end_itf = 0xFFU;
    const uint8_t *cs_ac = NULL;
    uint16_t cs_ac_len = 0;
    if (!locate_uac2_function(cfg_desc, &ctrl_itf, &first_itf, &end_itf, &cs_ac, &cs_ac_len)) {
        (void)usb_host_device_close(s_drv->client_hdl, dev_hdl);
        xSemaphoreGive(s_drv->dev_open_mutex);
        return ESP_ERR_NOT_SUPPORTED;
    }

    uac2_device_t *dev = (uac2_device_t *)calloc(1, sizeof(uac2_device_t));
    if (dev == NULL) {
        (void)usb_host_device_close(s_drv->client_hdl, dev_hdl);
        xSemaphoreGive(s_drv->dev_open_mutex);
        return ESP_ERR_NO_MEM;
    }

    dev->dev_hdl = dev_hdl;
    dev->addr = addr;
    dev->high_speed = (dinfo.speed == USB_SPEED_HIGH);
    dev->opened_cnt = 1U;
    dev->vid = dev_desc->idVendor;
    dev->pid = dev_desc->idProduct;
    dev->max_pkt0 = dev_desc->bMaxPacketSize0 ? dev_desc->bMaxPacketSize0 : 64U;
    dev->ctrl_iface_num = ctrl_itf;
    dev->fn_first_iface = first_itf;
    dev->fn_iface_end = end_itf;
    dev->cs_ac_len = cs_ac_len;
    dev->cs_ac_copy = (uint8_t *)malloc(cs_ac_len);
    dev->ctrl_mutex = xSemaphoreCreateMutex();
    dev->ctrl_done = xSemaphoreCreateBinary();

    copy_usb_str_ascii(dinfo.str_desc_product, dev->product, sizeof(dev->product));
    if (dev->product[0] == '\0') {
        copy_usb_str_ascii(dinfo.str_desc_manufacturer, dev->product, sizeof(dev->product));
    }
    if (dev->product[0] == '\0') {
        snprintf(dev->product, sizeof(dev->product), "%s", "UAC 2.0 Audio");
    }

    if (dev->cs_ac_copy == NULL || dev->ctrl_mutex == NULL || dev->ctrl_done == NULL ||
        usb_host_transfer_alloc(USB_SETUP_PACKET_SIZE + UAC2_CTRL_BUF_MAX_DATA, 0, &dev->ctrl_xfer) != ESP_OK) {
        destroy_uac2_device(dev);
        (void)usb_host_device_close(s_drv->client_hdl, dev_hdl);
        xSemaphoreGive(s_drv->dev_open_mutex);
        return ESP_ERR_NO_MEM;
    }
    memcpy(dev->cs_ac_copy, cs_ac, cs_ac_len);

    portENTER_CRITICAL(&s_lock);
    STAILQ_INSERT_TAIL(&s_drv->devices, dev, entry);
    portEXIT_CRITICAL(&s_lock);

    *out_dev = dev;
    xSemaphoreGive(s_drv->dev_open_mutex);
    return ESP_OK;
}

static void release_uac2_device(uac2_device_t *dev)
{
    if (dev == NULL || s_drv == NULL) {
        return;
    }
    xSemaphoreTake(s_drv->dev_open_mutex, portMAX_DELAY);

    bool last_ref = false;
    portENTER_CRITICAL(&s_lock);
    if (dev->opened_cnt > 0) {
        dev->opened_cnt--;
        if (dev->opened_cnt == 0) {
            STAILQ_REMOVE(&s_drv->devices, dev, uac2_device, entry);
            last_ref = true;
        }
    }
    portEXIT_CRITICAL(&s_lock);

    if (last_ref) {
        usb_device_handle_t hdl = dev->dev_hdl;
        destroy_uac2_device(dev);
        (void)usb_host_device_close(s_drv->client_hdl, hdl);
    }

    xSemaphoreGive(s_drv->dev_open_mutex);
}

static esp_err_t parse_streaming_interface(uac2_device_t *dev, uint8_t iface_num, struct uac2_iface *iface)
{
    const usb_config_desc_t *cfg_desc = NULL;
    ESP_RETURN_ON_ERROR(usb_host_get_active_config_descriptor(dev->dev_hdl, &cfg_desc), TAG, "no config desc");
    const uint16_t total_len = cfg_desc->wTotalLength;

    int alt_off = 0;
    const usb_intf_desc_t *alt0 = usb_parse_interface_descriptor(cfg_desc, iface_num, 0, &alt_off);
    if (alt0 == NULL || alt0->bInterfaceClass != USB_CLASS_AUDIO ||
        alt0->bInterfaceSubClass != UAC2_SUBCLASS_AUDIOSTREAMING ||
        alt0->bInterfaceProtocol != UAC2_PROTOCOL_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    const usb_standard_desc_t *cur = (const usb_standard_desc_t *)alt0;
    while ((cur = usb_parse_next_descriptor_of_type(cur, total_len,
                                                    USB_B_DESCRIPTOR_TYPE_INTERFACE, &alt_off)) != NULL) {
        const usb_intf_desc_t *alt_itf = (const usb_intf_desc_t *)cur;
        if (alt_itf->bInterfaceNumber != iface_num) {
            break;
        }
        if (alt_itf->bAlternateSetting == 0 || alt_itf->bNumEndpoints == 0) {
            continue;
        }
        if (iface->alt_count >= UAC2_MAX_ALT_SETTINGS) {
            break;
        }

        uac2_parsed_alt_t parsed = {0};
        parsed.alt_setting = alt_itf->bAlternateSetting;
        bool got_as_gen = false;
        bool got_fmt = false;
        bool got_data_ep = false;

        int sub_off = alt_off;
        const usb_standard_desc_t *sub = cur;
        while ((sub = usb_parse_next_descriptor(sub, total_len, &sub_off)) != NULL) {
            if (sub->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE ||
                sub->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE_ASSOCIATION) {
                break;
            }
            if (sub->bDescriptorType == UAC2_CS_INTERFACE) {
                const uint8_t *b = (const uint8_t *)sub;
                if (sub->bLength >= 16U && b[2] == UAC2_AS_GENERAL) {
                    const uint32_t bmFormats = rd_le32(&b[6]);
                    if (b[5] == UAC2_FORMAT_TYPE_I && (bmFormats & UAC2_BMFMT_PCM) != 0U) {
                        parsed.terminal_link = b[3];
                        parsed.channels = b[10];
                        got_as_gen = true;
                    }
                } else if (sub->bLength >= 6U && b[2] == UAC2_AS_FORMAT_TYPE && b[3] == UAC2_FORMAT_TYPE_I) {
                    parsed.subframe_size = b[4];
                    parsed.bit_resolution = b[5];
                    got_fmt = true;
                }
            } else if (sub->bDescriptorType == USB_B_DESCRIPTOR_TYPE_ENDPOINT &&
                       sub->bLength >= sizeof(usb_ep_desc_t)) {
                const usb_ep_desc_t *ep = (const usb_ep_desc_t *)sub;
                if (USB_EP_DESC_GET_XFERTYPE(ep) != USB_TRANSFER_TYPE_ISOCHRONOUS) {
                    continue;
                }
                const uint8_t usage = USB_EP_DESC_GET_USAGETYPE(ep);
                const bool dir_in = USB_EP_DESC_GET_EP_DIR(ep) != 0;

                if (usage == 1U && dir_in) {
                    /* Explicit Feedback IN Endpoint: clamp bInterval <= 6 so HCD interval <= 32 <= 61 QTDs */
                    if (ep->bInterval > 6U && desc_byte_writable(&ep->bInterval)) {
                        *((uint8_t *)&ep->bInterval) = 6U;
                    }
                    if (ep->bInterval >= 1U && ep->bInterval <= 6U && USB_EP_DESC_GET_MULT(ep) == 0U) {
                        parsed.fb_ep_addr = ep->bEndpointAddress;
                        parsed.fb_ep_mps = (uint16_t)USB_EP_DESC_GET_MPS(ep);
                        parsed.fb_bInterval = ep->bInterval;
                    }
                } else if (!got_data_ep && (usage == 0U || usage == 2U)) {
                    if (!dev->high_speed && ep->bInterval != 1U && desc_byte_writable(&ep->bInterval)) {
                        *((uint8_t *)&ep->bInterval) = 1U;
                    }
                    if (USB_EP_DESC_GET_MULT(ep) != 0U || ep->bInterval == 0U ||
                        (!dev->high_speed && ep->bInterval != 1U) ||
                        (dev->high_speed && ep->bInterval > 4U)) {
                        continue;
                    }
                    parsed.ep_addr = ep->bEndpointAddress;
                    parsed.ep_mps = (uint16_t)USB_EP_DESC_GET_MPS(ep);
                    parsed.ep_bInterval = ep->bInterval;
                    parsed.sync_type = (uint8_t)USB_EP_DESC_GET_SYNCTYPE(ep);
                    parsed.implicit_fb = (usage == 2U);
                    iface->is_rx = dir_in;
                    got_data_ep = true;
                }
            }
        }

        if (!got_as_gen || !got_fmt || !got_data_ep || parsed.ep_mps == 0 || parsed.ep_mps > UAC2_HCD_MAX_MPS) {
            continue;
        }

        (void)find_terminal_clock_and_channels(dev, parsed.terminal_link, &parsed.channels);
        if (parsed.channels == 0) {
            continue;
        }

        const uint8_t *fu = find_linked_feature_unit(dev, parsed.terminal_link, !iface->is_rx);
        if (fu != NULL && fu[0] >= 10U) {
            parsed.feature_unit_id = fu[3];
            const uint8_t slots = (uint8_t)((fu[0] - 6U) / 4U);
            for (uint8_t ch = 0; ch < slots && ch < 16U; ++ch) {
                const uint32_t bma = rd_le32(&fu[5U + ch * 4U]);
                const uint8_t mute_acc = (uint8_t)(bma & 0x03U);
                const uint8_t vol_acc = (uint8_t)((bma >> 2) & 0x03U);
                if (mute_acc & UAC2_CTRL_WRITE_MASK) {
                    parsed.mute_wr_map |= (uint16_t)(1U << ch);
                }
                if (vol_acc & UAC2_CTRL_WRITE_MASK) {
                    parsed.vol_wr_map |= (uint16_t)(1U << ch);
                }
                if (vol_acc & UAC2_CTRL_READ_MASK) {
                    parsed.vol_rd_map |= (uint16_t)(1U << ch);
                }
            }
        }

        iface->alts[iface->alt_count++] = parsed;
    }

    return iface->alt_count > 0 ? ESP_OK : ESP_ERR_NOT_FOUND;
}

static void read_fu_volume_range(struct uac2_iface *iface, const uac2_parsed_alt_t *alt)
{
    iface->vol_range_valid = false;
    if (alt->feature_unit_id == 0 || alt->vol_rd_map == 0) {
        return;
    }
    uint8_t ch = 0;
    for (uint8_t i = 0; i < 16U; ++i) {
        if (alt->vol_rd_map & (1U << i)) {
            ch = i;
            break;
        }
    }
    uint8_t rbuf[64] = {0};
    uint16_t got = 0;
    const uint16_t wValue = (uint16_t)((UAC2_FU_VOLUME_CONTROL << 8) | ch);
    const uint16_t wIndex = (uint16_t)(((uint16_t)alt->feature_unit_id << 8) | iface->parent->ctrl_iface_num);

    if (uac2_ctrl_xfer(iface->parent,
                       USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                           USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                       UAC2_REQ_RANGE, wValue, wIndex, rbuf, sizeof(rbuf), &got) == ESP_OK &&
        got >= 8U && rd_le16(rbuf) >= 1U) {
        const int16_t vmin = (int16_t)rd_le16(&rbuf[2]);
        const int16_t vmax = (int16_t)rd_le16(&rbuf[4]);
        const uint16_t vres = rd_le16(&rbuf[6]);
        if (vmax >= vmin) {
            iface->vol_min_db256 = vmin;
            iface->vol_max_db256 = vmax;
            iface->vol_res_db256 = vres > 0 ? vres : 256U;
            iface->vol_range_valid = true;
        }
    }
}

static void teardown_stream_locked(struct uac2_iface *iface)
{
    if (!iface->iface_claimed) {
        return;
    }

    const uac2_iface_state_t prev_state = iface->state;
    iface->state = UAC2_STATE_CLOSING;

    const uac2_parsed_alt_t *alt = &iface->alts[iface->active_alt_idx];
    const bool dev_present = (iface->parent != NULL) && !iface->parent->gone;

    /* Let in-flight ISOC URBs finish naturally (~2..6 ms) before halting/flushing pipes. */
    for (int wait_i = 0; wait_i < 10 && atomic_load(&iface->inflight_urbs) > 0; ++wait_i) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    if (dev_present && prev_state == UAC2_STATE_ACTIVE) {
        (void)uac2_set_interface(iface->parent, iface->iface_num, 0);
    }

    if (alt->ep_addr != 0 && iface->parent != NULL) {
        (void)usb_host_endpoint_halt(iface->parent->dev_hdl, alt->ep_addr);
        (void)usb_host_endpoint_flush(iface->parent->dev_hdl, alt->ep_addr);
        (void)usb_host_endpoint_clear(iface->parent->dev_hdl, alt->ep_addr);
    }
    if (alt->fb_ep_addr != 0 && iface->parent != NULL) {
        (void)usb_host_endpoint_halt(iface->parent->dev_hdl, alt->fb_ep_addr);
        (void)usb_host_endpoint_flush(iface->parent->dev_hdl, alt->fb_ep_addr);
        (void)usb_host_endpoint_clear(iface->parent->dev_hdl, alt->fb_ep_addr);
    }

    for (int wait_i = 0; wait_i < 25 && atomic_load(&iface->inflight_urbs) > 0; ++wait_i) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    if (iface->parent != NULL) {
        for (int attempt = 0; attempt < 5; ++attempt) {
            if (usb_host_interface_release(s_drv->client_hdl, iface->parent->dev_hdl, iface->iface_num) == ESP_OK) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    for (size_t i = 0; i < UAC2_DATA_NUM_URBS; ++i) {
        if (iface->data_urbs[i] != NULL) {
            (void)usb_host_transfer_free(iface->data_urbs[i]);
            iface->data_urbs[i] = NULL;
        }
        iface->data_urb_free[i] = false;
    }
    for (size_t i = 0; i < UAC2_FB_NUM_URBS; ++i) {
        if (iface->fb_urbs[i] != NULL) {
            (void)usb_host_transfer_free(iface->fb_urbs[i]);
            iface->fb_urbs[i] = NULL;
        }
    }

    rb_flush_all(iface->ringbuf);
    iface->iface_claimed = false;
    iface->state = dev_present ? UAC2_STATE_IDLE : UAC2_STATE_DISCONNECTED;
}

/*--------------------------------------------------------------------
 * Public UAC 2.0 Host API
 *--------------------------------------------------------------------*/
esp_err_t uac2_host_install(const uac2_host_driver_cfg_t *cfg)
{
    if (cfg == NULL || cfg->callback == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_drv != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uac2_driver_t *drv = (uac2_driver_t *)calloc(1, sizeof(uac2_driver_t));
    if (drv == NULL) {
        return ESP_ERR_NO_MEM;
    }

    drv->drv_cb = cfg->callback;
    drv->drv_cb_arg = cfg->callback_arg;
    drv->dev_open_mutex = xSemaphoreCreateMutex();
    STAILQ_INIT(&drv->devices);
    STAILQ_INIT(&drv->ifaces);
    if (drv->dev_open_mutex == NULL) {
        free(drv);
        return ESP_ERR_NO_MEM;
    }

    const usb_host_client_config_t client_cfg = {
        .is_synchronous = false,
        .max_num_event_msg = 16,
        .async = {
            .client_event_callback = uac2_client_event_cb,
            .callback_arg = NULL,
        },
    };
    const esp_err_t err = usb_host_client_register(&client_cfg, &drv->client_hdl);
    if (err != ESP_OK) {
        vSemaphoreDelete(drv->dev_open_mutex);
        free(drv);
        return err;
    }

    s_drv = drv;
    return ESP_OK;
}

esp_err_t uac2_host_uninstall(void)
{
    if (s_drv == NULL) {
        return ESP_OK;
    }
    portENTER_CRITICAL(&s_lock);
    const bool busy = !STAILQ_EMPTY(&s_drv->devices) || !STAILQ_EMPTY(&s_drv->ifaces);
    if (!busy) {
        s_drv->stopping = true;
    }
    portEXIT_CRITICAL(&s_lock);
    if (busy) {
        return ESP_ERR_INVALID_STATE;
    }

    (void)usb_host_client_unblock(s_drv->client_hdl);
    vTaskDelay(pdMS_TO_TICKS(10));
    (void)usb_host_client_deregister(s_drv->client_hdl);
    vSemaphoreDelete(s_drv->dev_open_mutex);
    free(s_drv);
    s_drv = NULL;
    return ESP_OK;
}

esp_err_t uac2_host_handle_events(TickType_t timeout)
{
    if (s_drv == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    const esp_err_t err = usb_host_client_handle_events(s_drv->client_hdl, timeout);
    if (s_drv->stopping) {
        return ESP_FAIL;
    }
    return err;
}

bool uac2_host_is_uac2_iface(uint8_t addr, uint8_t iface_num)
{
    if (s_drv == NULL || addr == 0) {
        return false;
    }
    xSemaphoreTake(s_drv->dev_open_mutex, portMAX_DELAY);

    bool is_uac2 = false;
    uac2_device_t *existing = find_uac2_dev_by_addr(addr);
    if (existing != NULL && !existing->gone) {
        const usb_config_desc_t *cfg_desc = NULL;
        if (usb_host_get_active_config_descriptor(existing->dev_hdl, &cfg_desc) == ESP_OK && cfg_desc != NULL) {
            const usb_intf_desc_t *itf = usb_parse_interface_descriptor(cfg_desc, iface_num, 0, NULL);
            is_uac2 = (itf != NULL && itf->bInterfaceClass == USB_CLASS_AUDIO &&
                       itf->bInterfaceProtocol == UAC2_PROTOCOL_V2);
        }
        xSemaphoreGive(s_drv->dev_open_mutex);
        return is_uac2;
    }

    usb_device_handle_t dev_hdl = NULL;
    if (usb_host_device_open(s_drv->client_hdl, addr, &dev_hdl) == ESP_OK) {
        const usb_config_desc_t *cfg_desc = NULL;
        if (usb_host_get_active_config_descriptor(dev_hdl, &cfg_desc) == ESP_OK && cfg_desc != NULL) {
            const usb_intf_desc_t *itf = usb_parse_interface_descriptor(cfg_desc, iface_num, 0, NULL);
            is_uac2 = (itf != NULL && itf->bInterfaceClass == USB_CLASS_AUDIO &&
                       itf->bInterfaceProtocol == UAC2_PROTOCOL_V2);
        }
        (void)usb_host_device_close(s_drv->client_hdl, dev_hdl);
    }

    xSemaphoreGive(s_drv->dev_open_mutex);
    return is_uac2;
}

bool uac2_host_is_addr_high_speed(uint8_t addr)
{
    if (s_drv == NULL || addr == 0) {
        return false;
    }
    xSemaphoreTake(s_drv->dev_open_mutex, portMAX_DELAY);
    bool hs = false;
    uac2_device_t *existing = find_uac2_dev_by_addr(addr);
    if (existing != NULL) {
        hs = existing->high_speed;
        xSemaphoreGive(s_drv->dev_open_mutex);
        return hs;
    }
    usb_device_handle_t dev_hdl = NULL;
    if (usb_host_device_open(s_drv->client_hdl, addr, &dev_hdl) == ESP_OK) {
        usb_device_info_t dinfo = {0};
        if (usb_host_device_info(dev_hdl, &dinfo) == ESP_OK) {
            hs = (dinfo.speed == USB_SPEED_HIGH);
        }
        (void)usb_host_device_close(s_drv->client_hdl, dev_hdl);
    }
    xSemaphoreGive(s_drv->dev_open_mutex);
    return hs;
}

esp_err_t uac2_host_device_open(const uac2_host_dev_cfg_t *cfg, uac2_host_dev_handle_t *out_handle)
{
    if (s_drv == NULL || cfg == NULL || out_handle == NULL || cfg->addr == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_handle = NULL;

    uac2_device_t *dev = NULL;
    esp_err_t err = acquire_uac2_device(cfg->addr, &dev);
    if (err != ESP_OK) {
        return err;
    }

    struct uac2_iface *iface = (struct uac2_iface *)calloc(1, sizeof(struct uac2_iface));
    if (iface == NULL) {
        release_uac2_device(dev);
        return ESP_ERR_NO_MEM;
    }

    iface->parent = dev;
    iface->iface_num = cfg->iface_num;
    iface->cfg_buf_bytes = cfg->buffer_size > 0 ? cfg->buffer_size : 3840U;
    iface->cb = cfg->callback;
    iface->cb_arg = cfg->callback_arg;
    iface->state_mutex = xSemaphoreCreateMutex();
    iface->rb_mutex = xSemaphoreCreateMutex();

    if (iface->state_mutex == NULL || iface->rb_mutex == NULL) {
        if (iface->state_mutex != NULL) {
            vSemaphoreDelete(iface->state_mutex);
        }
        if (iface->rb_mutex != NULL) {
            vSemaphoreDelete(iface->rb_mutex);
        }
        free(iface);
        release_uac2_device(dev);
        return ESP_ERR_NO_MEM;
    }

    err = parse_streaming_interface(dev, cfg->iface_num, iface);
    if (err != ESP_OK) {
        vSemaphoreDelete(iface->state_mutex);
        vSemaphoreDelete(iface->rb_mutex);
        free(iface);
        release_uac2_device(dev);
        return err;
    }

    portENTER_CRITICAL(&s_lock);
    STAILQ_INSERT_TAIL(&s_drv->ifaces, iface, entry);
    portEXIT_CRITICAL(&s_lock);

    *out_handle = iface;
    return ESP_OK;
}

esp_err_t uac2_host_get_device_info(uac2_host_dev_handle_t handle, uac2_dev_info_t *out_info)
{
    if (!is_iface_registered(handle) || out_info == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(out_info, 0, sizeof(*out_info));
    out_info->is_rx = handle->is_rx;
    out_info->high_speed = handle->parent->high_speed;
    out_info->addr = handle->parent->addr;
    out_info->iface_num = handle->iface_num;
    out_info->alt_count = handle->alt_count;
    out_info->vid = handle->parent->vid;
    out_info->pid = handle->parent->pid;
    snprintf(out_info->product, sizeof(out_info->product), "%s", handle->parent->product);
    return ESP_OK;
}

esp_err_t uac2_host_get_alt_param(uac2_host_dev_handle_t handle, uint8_t alt_idx_1_based,
                                  uint32_t target_rate_hz, uac2_alt_param_t *out_alt)
{
    if (!is_iface_registered(handle) || out_alt == NULL ||
        alt_idx_1_based == 0 || alt_idx_1_based > handle->alt_count) {
        return ESP_ERR_INVALID_ARG;
    }
    const uac2_parsed_alt_t *a = &handle->alts[alt_idx_1_based - 1U];
    const uint8_t clk_id = find_terminal_clock_and_channels(handle->parent, a->terminal_link, NULL);
    bool rate_ok = false;
    if (clk_id != 0) {
        rate_ok = resolve_and_configure_clock(handle->parent, clk_id, target_rate_hz, false, NULL);
    }

    /* Verify max packet size can carry target_rate_hz (+1 async slot margin) */
    const uint32_t units_per_sec = handle->parent->high_speed ? 8000U : 1000U;
    const uint32_t interval_units = 1U << (a->ep_bInterval - 1U);
    const uint32_t frame_bytes = (uint32_t)a->channels * a->subframe_size;
    const uint32_t nom_ceil = (target_rate_hz * interval_units + units_per_sec - 1U) / units_per_sec;
    if (frame_bytes == 0 || (nom_ceil * frame_bytes) > a->ep_mps) {
        rate_ok = false;
    }

    memset(out_alt, 0, sizeof(*out_alt));
    out_alt->alt_setting = a->alt_setting;
    out_alt->channels = a->channels;
    out_alt->subframe_size = a->subframe_size;
    out_alt->bit_resolution = a->bit_resolution;
    out_alt->sync_type = a->sync_type;
    out_alt->has_feedback_ep = (a->fb_ep_addr != 0);
    out_alt->implicit_feedback = a->implicit_fb;
    out_alt->rate_48k_supported = rate_ok;
    return ESP_OK;
}

esp_err_t uac2_host_device_start(uac2_host_dev_handle_t handle, uint8_t alt_idx_1_based, uint32_t sample_rate_hz)
{
    if (!is_iface_registered(handle) || alt_idx_1_based == 0 ||
        alt_idx_1_based > handle->alt_count || sample_rate_hz == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(handle->state_mutex, portMAX_DELAY);
    if (handle->state != UAC2_STATE_IDLE || handle->parent->gone) {
        xSemaphoreGive(handle->state_mutex);
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t idx = (uint8_t)(alt_idx_1_based - 1U);
    const uac2_parsed_alt_t *alt = &handle->alts[idx];

    /* 1. Configure UAC 2.0 Clock Selector & Clock Source BEFORE SET_INTERFACE(alt). */
    const uint8_t start_clk = find_terminal_clock_and_channels(handle->parent, alt->terminal_link, NULL);
    if (start_clk == 0 || !resolve_and_configure_clock(handle->parent, start_clk, sample_rate_hz, true, NULL)) {
        xSemaphoreGive(handle->state_mutex);
        return ESP_ERR_NOT_SUPPORTED;
    }

    /* 2. Compute microframe/frame timing for ~2.0 ms URB cadence (500 Hz IRQ rate on both FS and HS). */
    const bool is_hs = handle->parent->high_speed;
    const uint32_t units_per_sec = is_hs ? 8000U : 1000U;
    const uint32_t interval_units = 1U << (alt->ep_bInterval - 1U);
    const uint32_t target_units = is_hs ? 16U : 2U; /* 16 * 125 us = 2.0 ms; 2 * 1 ms = 2.0 ms */
    uint32_t pkts_per_urb = target_units >= interval_units ? (target_units / interval_units) : 1U;
    if (pkts_per_urb * interval_units > UAC2_HCD_MAX_ISOC_QTDS) {
        pkts_per_urb = UAC2_HCD_MAX_ISOC_QTDS / interval_units;
    }
    if (pkts_per_urb == 0) {
        pkts_per_urb = 1U;
    }

    const uint32_t frame_bytes = (uint32_t)alt->channels * alt->subframe_size;
    const uint32_t nom_q16 = (uint32_t)((((uint64_t)sample_rate_hz << 16) * interval_units) / units_per_sec);
    const uint32_t min_q16 = nom_q16 > 0x10000U ? (nom_q16 - 0x10000U) : nom_q16;
    const uint32_t max_q16 = nom_q16 + 0x10000U;
    const uint32_t max_pkt_frames = (max_q16 + 0xFFFFU) >> 16;
    const uint32_t max_urb_bytes = pkts_per_urb * max_pkt_frames * frame_bytes;

    /* 3. Allocate byte ringbuffer (PSRAM-backed when CONFIG_SPIRAM is active). */
    if (handle->ringbuf != NULL) {
        vRingbufferDelete(handle->ringbuf);
        handle->ringbuf = NULL;
    }
    uint32_t rb_bytes = handle->cfg_buf_bytes;
    if (rb_bytes < max_urb_bytes * 4U) {
        rb_bytes = max_urb_bytes * 4U;
    }
    handle->ringbuf = xRingbufferCreate(rb_bytes, RINGBUF_TYPE_BYTEBUF);
    if (handle->ringbuf == NULL) {
        xSemaphoreGive(handle->state_mutex);
        return ESP_ERR_NO_MEM;
    }
    handle->rb_size = rb_bytes;
    handle->rb_threshold = handle->is_rx ? 1U : max_urb_bytes;

    /* 4. Claim interface and allocate data + optional explicit feedback URBs. */
    esp_err_t err = usb_host_interface_claim(s_drv->client_hdl, handle->parent->dev_hdl,
                                             handle->iface_num, alt->alt_setting);
    if (err != ESP_OK) {
        xSemaphoreGive(handle->state_mutex);
        return err;
    }

    handle->active_alt_idx = idx;
    handle->iface_claimed = true;
    handle->sample_rate_hz = sample_rate_hz;
    handle->frame_bytes = frame_bytes;
    handle->interval_units = interval_units;
    handle->pkts_per_urb = pkts_per_urb;
    handle->nom_pkt_frames_q16 = nom_q16;
    handle->min_pkt_frames_q16 = min_q16;
    handle->max_pkt_frames_q16 = max_q16;
    atomic_store(&handle->fb_pkt_frames_q16, nom_q16);
    handle->tx_frac_q16 = 0;
    handle->max_urb_bytes = max_urb_bytes;
    atomic_store(&handle->inflight_urbs, 0);

    for (size_t i = 0; i < UAC2_DATA_NUM_URBS; ++i) {
        err = usb_host_transfer_alloc((size_t)alt->ep_mps * pkts_per_urb, (int)pkts_per_urb, &handle->data_urbs[i]);
        if (err != ESP_OK) {
            teardown_stream_locked(handle);
            xSemaphoreGive(handle->state_mutex);
            return err;
        }
        handle->data_urb_free[i] = true;
    }

    if (!handle->is_rx && alt->fb_ep_addr != 0 && alt->fb_ep_mps >= 3U) {
        for (size_t i = 0; i < UAC2_FB_NUM_URBS; ++i) {
            err = usb_host_transfer_alloc(alt->fb_ep_mps, 1, &handle->fb_urbs[i]);
            if (err != ESP_OK) {
                teardown_stream_locked(handle);
                xSemaphoreGive(handle->state_mutex);
                return err;
            }
        }
    }

    /* 5. Activate alternate setting on device via SET_INTERFACE. */
    err = uac2_set_interface(handle->parent, handle->iface_num, alt->alt_setting);
    if (err != ESP_OK) {
        teardown_stream_locked(handle);
        xSemaphoreGive(handle->state_mutex);
        return err;
    }

    /* 6. Read Feature Unit volume range once active. */
    read_fu_volume_range(handle, alt);

    handle->state = UAC2_STATE_ACTIVE;

    /* 7. Kick off RX and/or Explicit Feedback URBs; TX URBs launch on first uac2_host_device_write(). */
    if (handle->is_rx) {
        for (size_t i = 0; i < UAC2_DATA_NUM_URBS; ++i) {
            usb_transfer_t *xfer = handle->data_urbs[i];
            xfer->device_handle = handle->parent->dev_hdl;
            xfer->bEndpointAddress = alt->ep_addr;
            xfer->callback = rx_urb_done_cb;
            xfer->context = handle;
            xfer->timeout_ms = 100U;
            xfer->num_bytes = (int)(alt->ep_mps * pkts_per_urb);
            for (uint32_t p = 0; p < pkts_per_urb; ++p) {
                xfer->isoc_packet_desc[p].num_bytes = alt->ep_mps;
            }
            handle->data_urb_free[i] = false;
            atomic_fetch_add(&handle->inflight_urbs, 1);
            err = usb_host_transfer_submit(xfer);
            if (err != ESP_OK) {
                atomic_fetch_sub(&handle->inflight_urbs, 1);
                teardown_stream_locked(handle);
                xSemaphoreGive(handle->state_mutex);
                return err;
            }
        }
    } else {
        for (size_t i = 0; i < UAC2_DATA_NUM_URBS; ++i) {
            usb_transfer_t *xfer = handle->data_urbs[i];
            xfer->device_handle = handle->parent->dev_hdl;
            xfer->bEndpointAddress = alt->ep_addr;
            xfer->callback = tx_urb_done_cb;
            xfer->context = handle;
            xfer->timeout_ms = 100U;
            memset(xfer->data_buffer, 0, xfer->data_buffer_size);
        }
        if (alt->fb_ep_addr != 0) {
            for (size_t i = 0; i < UAC2_FB_NUM_URBS; ++i) {
                usb_transfer_t *fb = handle->fb_urbs[i];
                if (fb == NULL) {
                    continue;
                }
                fb->device_handle = handle->parent->dev_hdl;
                fb->bEndpointAddress = alt->fb_ep_addr;
                fb->callback = fb_urb_done_cb;
                fb->context = handle;
                fb->timeout_ms = 100U;
                fb->num_bytes = alt->fb_ep_mps;
                fb->isoc_packet_desc[0].num_bytes = alt->fb_ep_mps;
                atomic_fetch_add(&handle->inflight_urbs, 1);
                if (usb_host_transfer_submit(fb) != ESP_OK) {
                    atomic_fetch_sub(&handle->inflight_urbs, 1);
                }
            }
        }
    }

    xSemaphoreGive(handle->state_mutex);
    return ESP_OK;
}

esp_err_t uac2_host_device_stop(uac2_host_dev_handle_t handle)
{
    if (!is_iface_registered(handle)) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(handle->state_mutex, portMAX_DELAY);
    teardown_stream_locked(handle);
    xSemaphoreGive(handle->state_mutex);
    return ESP_OK;
}

esp_err_t uac2_host_device_close(uac2_host_dev_handle_t handle)
{
    if (!is_iface_registered(handle)) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(handle->state_mutex, portMAX_DELAY);
    teardown_stream_locked(handle);

    portENTER_CRITICAL(&s_lock);
    STAILQ_REMOVE(&s_drv->ifaces, handle, uac2_iface, entry);
    portEXIT_CRITICAL(&s_lock);

    uac2_device_t *parent = handle->parent;
    handle->parent = NULL;
    handle->cb = NULL;

    if (handle->ringbuf != NULL) {
        if (handle->is_rx) {
            uint8_t dummy = 0;
            (void)xRingbufferSend(handle->ringbuf, &dummy, 1, 0);
        } else {
            rb_flush_all(handle->ringbuf);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        vRingbufferDelete(handle->ringbuf);
        handle->ringbuf = NULL;
    }
    xSemaphoreGive(handle->state_mutex);

    vSemaphoreDelete(handle->state_mutex);
    vSemaphoreDelete(handle->rb_mutex);
    free(handle);

    release_uac2_device(parent);
    return ESP_OK;
}

esp_err_t uac2_host_device_read(uac2_host_dev_handle_t handle, uint8_t *dst, uint32_t max_bytes,
                                uint32_t *out_bytes_read, TickType_t timeout)
{
    if (!is_iface_registered(handle) || dst == NULL || out_bytes_read == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_bytes_read = 0;
    if (handle->state != UAC2_STATE_ACTIVE || handle->ringbuf == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    size_t got = 0;
    const esp_err_t err = rb_pop_bytes(handle->ringbuf, dst, max_bytes, &got, timeout);
    *out_bytes_read = (uint32_t)got;
    return err;
}

esp_err_t uac2_host_device_write(uac2_host_dev_handle_t handle, const uint8_t *src, uint32_t len_bytes,
                                 TickType_t timeout)
{
    if (!is_iface_registered(handle) || src == NULL || len_bytes == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (handle->state != UAC2_STATE_ACTIVE || handle->ringbuf == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xRingbufferSend(handle->ringbuf, src, len_bytes, timeout) != pdTRUE) {
        return ESP_FAIL;
    }

    for (uint32_t i = 0; i < UAC2_DATA_NUM_URBS; ++i) {
        bool was_free = false;
        portENTER_CRITICAL(&s_lock);
        if (handle->data_urb_free[i] && handle->state == UAC2_STATE_ACTIVE) {
            handle->data_urb_free[i] = false;
            was_free = true;
        }
        portEXIT_CRITICAL(&s_lock);

        if (was_free) {
            if (!try_submit_tx_urb(handle, i)) {
                portENTER_CRITICAL(&s_lock);
                handle->data_urb_free[i] = true;
                portEXIT_CRITICAL(&s_lock);
                break;
            }
        }
    }
    return ESP_OK;
}

bool uac2_host_tx_needs_data(uac2_host_dev_handle_t handle)
{
    if (!is_iface_registered(handle) || handle->state != UAC2_STATE_ACTIVE || handle->ringbuf == NULL) {
        return false;
    }
    return rb_get_waiting(handle->ringbuf) <= handle->rb_threshold;
}

esp_err_t uac2_host_device_set_mute(uac2_host_dev_handle_t handle, bool mute)
{
    if (!is_iface_registered(handle) || handle->state != UAC2_STATE_ACTIVE) {
        return ESP_ERR_INVALID_STATE;
    }
    const uac2_parsed_alt_t *alt = &handle->alts[handle->active_alt_idx];
    if (alt->feature_unit_id == 0 || alt->mute_wr_map == 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uint16_t wIndex = (uint16_t)(((uint16_t)alt->feature_unit_id << 8) | handle->parent->ctrl_iface_num);
    uint8_t val = mute ? 1U : 0U;
    bool any_ok = false;

    for (uint8_t ch = 0; ch < 16U; ++ch) {
        if (alt->mute_wr_map & (1U << ch)) {
            const uint16_t wValue = (uint16_t)((UAC2_FU_MUTE_CONTROL << 8) | ch);
            if (uac2_ctrl_xfer(handle->parent,
                               USB_BM_REQUEST_TYPE_DIR_OUT | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                   USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                               UAC2_REQ_CUR, wValue, wIndex, &val, 1, NULL) == ESP_OK) {
                any_ok = true;
            }
        }
    }
    return any_ok ? ESP_OK : ESP_FAIL;
}

esp_err_t uac2_host_device_set_volume(uac2_host_dev_handle_t handle, uint8_t vol_0_100)
{
    if (!is_iface_registered(handle) || handle->state != UAC2_STATE_ACTIVE) {
        return ESP_ERR_INVALID_STATE;
    }
    const uac2_parsed_alt_t *alt = &handle->alts[handle->active_alt_idx];
    if (alt->feature_unit_id == 0 || alt->vol_wr_map == 0 || !handle->vol_range_valid) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    const float min_db = (float)handle->vol_min_db256 / 256.0f;
    const float max_db = (float)handle->vol_max_db256 / 256.0f;
    const float res_db = (float)handle->vol_res_db256 / 256.0f;
    float target_db = min_db + (max_db - min_db) * ((float)(vol_0_100 > 100U ? 100U : vol_0_100) * 0.01f);
    if (res_db > 0.0f) {
        target_db = roundf(target_db / res_db) * res_db;
    }
    int32_t db256 = (int32_t)lroundf(target_db * 256.0f);
    if (db256 < handle->vol_min_db256) {
        db256 = handle->vol_min_db256;
    } else if (db256 > handle->vol_max_db256) {
        db256 = handle->vol_max_db256;
    }

    uint8_t buf[2] = {(uint8_t)(db256 & 0xFF), (uint8_t)((db256 >> 8) & 0xFF)};
    const uint16_t wIndex = (uint16_t)(((uint16_t)alt->feature_unit_id << 8) | handle->parent->ctrl_iface_num);
    bool any_ok = false;

    for (uint8_t ch = 0; ch < 16U; ++ch) {
        if (alt->vol_wr_map & (1U << ch)) {
            const uint16_t wValue = (uint16_t)((UAC2_FU_VOLUME_CONTROL << 8) | ch);
            if (uac2_ctrl_xfer(handle->parent,
                               USB_BM_REQUEST_TYPE_DIR_OUT | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                                   USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                               UAC2_REQ_CUR, wValue, wIndex, buf, 2, NULL) == ESP_OK) {
                any_ok = true;
            }
        }
    }
    return any_ok ? ESP_OK : ESP_FAIL;
}
