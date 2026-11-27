#include "uac_audio.h"

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "usb/uac_host.h"
#include "usb/usb_host.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <string.h>

static const char *TAG = "uac_audio";

#define UAC_AUDIO_EVT_QUEUE_CAP 16
#define UAC_AUDIO_FS_MAX_PACKET 1023U
#define UAC_RING_FRAMES         1024U
#define UAC_RING_MASK           (UAC_RING_FRAMES - 1U)
#define UAC_TARGET_FILL_FRAMES  256.0f
#define UAC_URB_PACKETS         CONFIG_UAC_NUM_PACKETS_PER_URB
#define UAC_MAX_FRAME_BYTES     32U
/* Max URB bytes across up to 8ch x 4B x 48f/ms x UAC_URB_PACKETS. */
#define UAC_IO_SCRATCH_BYTES    (48U * UAC_MAX_FRAME_BYTES * UAC_URB_PACKETS)

typedef enum {
    UAC_EVT_DRIVER_RX_CONN = 0,
    UAC_EVT_DRIVER_TX_CONN,
    UAC_EVT_DEVICE_DISCONN,
    UAC_EVT_DEVICE_XFER_ERR,
    UAC_EVT_APPLY_TX_VOL,
} uac_evt_kind_t;

typedef struct {
    uac_evt_kind_t kind;
    uint8_t addr;
    uint8_t iface_num;
    uac_host_device_handle_t handle;
} uac_evt_item_t;

typedef struct {
    float *buf;
    atomic_uint_fast32_t wr;
    atomic_uint_fast32_t rd;
    atomic_uint_fast32_t underruns;
    atomic_uint_fast32_t overruns;
} uac_spsc_ring_t;

typedef struct {
    bool primed;
    float phase;
    float err_lpf;
    float err_int;
    float last_sample;
    uint32_t fade_in_rem;
} uac_resampler_t;

typedef struct {
    uac_host_device_handle_t handle;
    uac_audio_stream_info_t info;
    bool closing;
    uint8_t io_in_flight;
} uac_slot_t;

static portMUX_TYPE s_spinlock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_mgr_mutex = NULL;
static SemaphoreHandle_t s_rx_sem = NULL;
static SemaphoreHandle_t s_tx_sem = NULL;
static uac_audio_config_t s_cfg = {0};
static bool s_initialized = false;

static uac_evt_item_t s_evt_ring[UAC_AUDIO_EVT_QUEUE_CAP];
static uint8_t s_evt_head = 0;
static uint8_t s_evt_tail = 0;
static uint8_t s_evt_count = 0;

static uac_slot_t s_rx = {0};
static uac_slot_t s_tx = {0};

static uac_spsc_ring_t s_rx_ring = {0};
static uac_spsc_ring_t s_tx_ring = {0};
/* Owned exclusively by audio_task (RX consumer). */
static uac_resampler_t s_rx_rs = {0};
/* Owned exclusively by usb_tx_task (TX consumer). */
static uac_resampler_t s_tx_rs = {0};

/* Frame remainder & scratch owned exclusively by uac_rx_task / uac_tx_task (keeps stacks shallow). */
static uint8_t s_rx_rem[UAC_MAX_FRAME_BYTES];
static uint8_t s_rx_io_buf[UAC_MAX_FRAME_BYTES + UAC_IO_SCRATCH_BYTES];
static float s_rx_decoded_buf[48U * UAC_URB_PACKETS + 2U];
static uint8_t s_tx_io_buf[UAC_IO_SCRATCH_BYTES];
static float s_tx_mono_buf[48U * UAC_URB_PACKETS];
static uint8_t s_rx_rem_len = 0;
static uint32_t s_rx_stream_gen = 0;
static uint32_t s_rx_local_gen = 0;
static uint32_t s_tx_stream_gen = 0;
static uint32_t s_tx_local_gen = 0;

static atomic_int s_in_ch = 1;
static atomic_int s_out_vol = 85;
static _Atomic uint32_t s_tx_sw_gain_bits = 0x3f800000u; /* 1.0f */
static atomic_bool s_rx_routed = false;
static atomic_bool s_tx_routed = false;

static inline uint32_t f32_to_bits(float v)
{
    uint32_t b = 0;
    memcpy(&b, &v, sizeof(b));
    return b;
}

static inline float bits_to_f32(uint32_t b)
{
    float v = 0.0f;
    memcpy(&v, &b, sizeof(v));
    return v;
}

static inline float clamp_unit(float x)
{
    return x < -1.0f ? -1.0f : (x > 1.0f ? 1.0f : x);
}

static void push_event(const uac_evt_item_t *ev)
{
    bool pushed = false;
    portENTER_CRITICAL(&s_spinlock);
    /* Coalesce duplicate volume updates if one is already pending. */
    if (ev->kind == UAC_EVT_APPLY_TX_VOL) {
        for (uint8_t i = 0; i < s_evt_count; ++i) {
            const uint8_t idx = (uint8_t)((s_evt_tail + i) % UAC_AUDIO_EVT_QUEUE_CAP);
            if (s_evt_ring[idx].kind == UAC_EVT_APPLY_TX_VOL) {
                portEXIT_CRITICAL(&s_spinlock);
                return;
            }
        }
    }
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
    if (event == UAC_HOST_DEVICE_EVENT_RX_DONE) {
        if (s_rx_sem != NULL) {
            (void)xSemaphoreGive(s_rx_sem);
        }
        return;
    }
    if (event == UAC_HOST_DEVICE_EVENT_TX_DONE) {
        if (s_tx_sem != NULL) {
            (void)xSemaphoreGive(s_tx_sem);
        }
        return;
    }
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
    if (max_pkt == 0 || max_pkt > UAC_AUDIO_FS_MAX_PACKET || frame_bytes > UAC_MAX_FRAME_BYTES) {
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

static void apply_tx_volume_locked(uac_host_device_handle_t handle)
{
    const int vol = atomic_load_explicit(&s_out_vol, memory_order_relaxed);
    if (vol <= 0) {
        (void)uac_host_device_set_mute(handle, true);
        atomic_store_explicit(&s_tx_sw_gain_bits, f32_to_bits(0.0f), memory_order_relaxed);
        return;
    }

    (void)uac_host_device_set_mute(handle, false);
    const esp_err_t verr = uac_host_device_set_volume(handle, (uint8_t)vol);
    if (verr == ESP_OK) {
        /* Device Feature Unit applied hardware attenuation; preserve full digital bit depth. */
        atomic_store_explicit(&s_tx_sw_gain_bits, f32_to_bits(1.0f), memory_order_relaxed);
    } else {
        /* Fallback quadratic audio-taper gain when USB DAC exposes no Feature Unit volume control. */
        const float norm = (float)vol * 0.01f;
        const float sw_gain = vol >= 100 ? 1.0f : (norm * norm);
        atomic_store_explicit(&s_tx_sw_gain_bits, f32_to_bits(sw_gain), memory_order_relaxed);
    }
}

static void open_uac_slot(bool is_rx, uint8_t addr, uint8_t iface_num)
{
    uac_slot_t *slot = is_rx ? &s_rx : &s_tx;
    if (slot->handle != NULL) {
        ESP_LOGW(TAG, "UAC %s addr=%u iface=%u ignored (slot already active at addr=%u iface=%u)",
                 is_rx ? "RX" : "TX", addr, iface_num, slot->info.addr, slot->info.iface_num);
        return;
    }

    /* Threshold = 1 byte fires RX_DONE on every completed RX URB and TX_DONE whenever all 3 TX URBs
     * have popped the staged URB, keeping exact 1-URB (~2 ms) staging without ringbuffer bloat. */
    const uint32_t buf_bytes = is_rx ? s_cfg.driver_rx_buf_bytes : s_cfg.driver_tx_buf_bytes;
    const uac_host_device_config_t dev_cfg = {
        .addr = addr,
        .iface_num = iface_num,
        .buffer_size = buf_bytes,
        .buffer_threshold = 1U,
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

        const uac_host_stream_config_t stm_cfg = {
            .channels = snap.channels,
            .bit_resolution = snap.bit_resolution,
            .sample_freq = snap.sample_rate_hz,
            .flags = 0,
        };
        const esp_err_t st_err = uac_host_device_start(handle, &stm_cfg);
        if (st_err == ESP_OK) {
            snap.streaming = true;
            if (is_rx) {
                (void)uac_host_device_set_mute(handle, false);
            } else {
                apply_tx_volume_locked(handle);
            }
            ESP_LOGI(TAG,
                     "UAC %s streaming: \"%s\" (%04x:%04x) addr=%u iface=%u alt=%u -> %" PRIu32
                     " Hz, %u-bit/%uB, %uch",
                     is_rx ? "RX" : "TX", snap.product, snap.vid, snap.pid, addr, iface_num, alt_idx,
                     snap.sample_rate_hz, snap.bit_resolution, snap.subframe_size, snap.channels);
        } else {
            ESP_LOGE(TAG, "UAC %s stream start failed (\"%s\" %04x:%04x): %s", is_rx ? "RX" : "TX", snap.product,
                     snap.vid, snap.pid, esp_err_to_name(st_err));
        }
    } else {
        ESP_LOGW(TAG, "UAC %s connected: \"%s\" (%04x:%04x) addr=%u iface=%u has no %" PRIu32 " Hz 16/24/32-bit PCM alt",
                 is_rx ? "RX" : "TX", snap.product, snap.vid, snap.pid, addr, iface_num, s_cfg.sample_rate_hz);
    }

    portENTER_CRITICAL(&s_spinlock);
    slot->handle = handle;
    slot->info = snap;
    slot->closing = false;
    slot->io_in_flight = 0;
    if (is_rx) {
        s_rx_stream_gen++;
    } else {
        s_tx_stream_gen++;
    }
    portEXIT_CRITICAL(&s_spinlock);

    if (snap.streaming) {
        if (is_rx && s_rx_sem != NULL) {
            (void)xSemaphoreGive(s_rx_sem);
        } else if (!is_rx && s_tx_sem != NULL) {
            (void)xSemaphoreGive(s_tx_sem);
        }
    }
}

static void close_uac_handle(uac_host_device_handle_t handle)
{
    if (handle == NULL) {
        return;
    }
    uac_slot_t *slot = NULL;
    const char *dir = NULL;
    uac_audio_stream_info_t old_info = {0};

    portENTER_CRITICAL(&s_spinlock);
    if (s_rx.handle == handle) {
        slot = &s_rx;
        dir = "RX";
    } else if (s_tx.handle == handle) {
        slot = &s_tx;
        dir = "TX";
    }
    if (slot != NULL) {
        old_info = slot->info;
        slot->closing = true;
        slot->info.streaming = false;
        slot->info.connected = false;
    }
    portEXIT_CRITICAL(&s_spinlock);

    if (slot == NULL) {
        return;
    }

    /* Wait for any active pump step (< 5 ms) to exit before deleting uac_host ringbuf. */
    for (int wait_i = 0; wait_i < 25; ++wait_i) {
        uint8_t busy = 0;
        portENTER_CRITICAL(&s_spinlock);
        busy = slot->io_in_flight;
        portEXIT_CRITICAL(&s_spinlock);
        if (busy == 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    portENTER_CRITICAL(&s_spinlock);
    memset(slot, 0, sizeof(*slot));
    portEXIT_CRITICAL(&s_spinlock);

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

IRAM_ATTR static float unpack_pcm_sample(const uint8_t *p, uint8_t bit_res, uint8_t subframe_size)
{
    if (subframe_size == 2) {
        const int16_t s16 = (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
        return (float)s16 * (1.0f / 32768.0f);
    }
    if (subframe_size == 3) {
        int32_t s24 = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16));
        if (s24 & 0x00800000) {
            s24 |= ~0x00FFFFFF;
        }
        return (float)s24 * (1.0f / 8388608.0f);
    }
    if (subframe_size == 4) {
        (void)bit_res;
        const int32_t s32 =
            (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
        return (float)s32 * (1.0f / 2147483648.0f);
    }
    return 0.0f;
}

IRAM_ATTR static void pack_pcm_subframe(float sample, uint8_t *dst, uint8_t bit_res, uint8_t subframe_size)
{
    const float c = clamp_unit(sample);
    if (subframe_size == 2) {
        int32_t s = 0;
#if defined(__riscv) && defined(__riscv_flen)
        asm volatile("fcvt.w.s %0, %1, rne" : "=r"(s) : "f"(c * 32767.0f));
#else
        s = (int32_t)(c * 32767.0f);
#endif
        if (s > 32767) {
            s = 32767;
        } else if (s < -32768) {
            s = -32768;
        }
        dst[0] = (uint8_t)(s & 0xFF);
        dst[1] = (uint8_t)((s >> 8) & 0xFF);
        return;
    }
    if (subframe_size == 3) {
        int32_t s = 0;
#if defined(__riscv) && defined(__riscv_flen)
        asm volatile("fcvt.w.s %0, %1, rne" : "=r"(s) : "f"(c * 8388607.0f));
#else
        s = (int32_t)(c * 8388607.0f);
#endif
        if (s > 8388607) {
            s = 8388607;
        } else if (s < -8388608) {
            s = -8388608;
        }
        dst[0] = (uint8_t)(s & 0xFF);
        dst[1] = (uint8_t)((s >> 8) & 0xFF);
        dst[2] = (uint8_t)((s >> 16) & 0xFF);
        return;
    }
    if (subframe_size == 4) {
        /* 2147483520.0f is the largest exact IEEE float32 <= INT32_MAX, preventing int32 overflow. */
        int32_t s = 0;
#if defined(__riscv) && defined(__riscv_flen)
        asm volatile("fcvt.w.s %0, %1, rne" : "=r"(s) : "f"(c * 2147483520.0f));
#else
        s = (int32_t)(c * 2147483520.0f);
#endif
        if (bit_res == 24) {
            s &= ~0xFF;
        }
        dst[0] = (uint8_t)(s & 0xFF);
        dst[1] = (uint8_t)((s >> 8) & 0xFF);
        dst[2] = (uint8_t)((s >> 16) & 0xFF);
        dst[3] = (uint8_t)((s >> 24) & 0xFF);
    }
}

IRAM_ATTR static void spsc_push_f32(uac_spsc_ring_t *r, const float *src, size_t frames, bool count_overrun)
{
    if (r->buf == NULL || frames == 0) {
        return;
    }
    const uint32_t wr = atomic_load_explicit(&r->wr, memory_order_relaxed);
    const uint32_t rd = atomic_load_explicit(&r->rd, memory_order_acquire);
    const uint32_t used = wr - rd;
    const uint32_t space = used < UAC_RING_FRAMES ? (UAC_RING_FRAMES - used) : 0U;
    size_t to_write = frames;
    if (to_write > space) {
        to_write = space;
        if (count_overrun) {
            atomic_fetch_add_explicit(&r->overruns, 1U, memory_order_relaxed);
        }
    }
    for (size_t i = 0; i < to_write; ++i) {
        r->buf[(wr + (uint32_t)i) & UAC_RING_MASK] = src[i];
    }
    atomic_store_explicit(&r->wr, wr + (uint32_t)to_write, memory_order_release);
}

IRAM_ATTR static bool spsc_read_resampled_f32(uac_spsc_ring_t *r, uac_resampler_t *rs, float *dst, size_t out_frames,
                                              bool count_underrun)
{
    if (r->buf == NULL || out_frames == 0) {
        if (dst != NULL && out_frames > 0) {
            memset(dst, 0, out_frames * sizeof(float));
        }
        return false;
    }

    uint32_t wr = atomic_load_explicit(&r->wr, memory_order_acquire);
    uint32_t rd = atomic_load_explicit(&r->rd, memory_order_relaxed);
    uint32_t avail = wr - rd;

    if (!rs->primed) {
        if (avail < (uint32_t)UAC_TARGET_FILL_FRAMES) {
            float s = rs->last_sample;
            for (size_t i = 0; i < out_frames; ++i) {
                s *= 0.90f;
                dst[i] = s;
            }
            rs->last_sample = (s > -1.0e-6f && s < 1.0e-6f) ? 0.0f : s;
            return false;
        }
        /* Trim any excess prefill so cross-route switches always start at exact 5.33 ms target fill. */
        if (avail > (uint32_t)(UAC_TARGET_FILL_FRAMES + 128.0f)) {
            rd = wr - (uint32_t)UAC_TARGET_FILL_FRAMES;
            atomic_store_explicit(&r->rd, rd, memory_order_release);
            avail = (uint32_t)UAC_TARGET_FILL_FRAMES;
        }
        rs->primed = true;
        rs->phase = 0.0f;
        rs->err_lpf = 0.0f;
        rs->err_int = 0.0f;
        rs->fade_in_rem = 64U;
    }

    if (avail < (uint32_t)(out_frames + 2U)) {
        rs->primed = false;
        if (count_underrun) {
            atomic_fetch_add_explicit(&r->underruns, 1U, memory_order_relaxed);
        }
        float s = rs->last_sample;
        for (size_t i = 0; i < out_frames; ++i) {
            s *= 0.90f;
            dst[i] = s;
        }
        rs->last_sample = 0.0f;
        return false;
    }

    const float err = (float)avail - UAC_TARGET_FILL_FRAMES;
    rs->err_lpf += 0.05f * (err - rs->err_lpf);
    rs->err_int += 2.0e-7f * rs->err_lpf;
    if (rs->err_int > 0.0020f) {
        rs->err_int = 0.0020f;
    } else if (rs->err_int < -0.0020f) {
        rs->err_int = -0.0020f;
    }
    float step = 1.0f + (4.0e-5f * rs->err_lpf) + rs->err_int;
    if (step > 1.0025f) {
        step = 1.0025f;
    } else if (step < 0.9975f) {
        step = 0.9975f;
    }

    float ph = rs->phase;
    uint32_t cur_rd = rd;
    for (size_t i = 0; i < out_frames; ++i) {
        const float s0 = r->buf[cur_rd & UAC_RING_MASK];
        const float s1 = r->buf[(cur_rd + 1U) & UAC_RING_MASK];
        float s = s0 + ph * (s1 - s0);
        if (rs->fade_in_rem > 0) {
            const float g = (float)(65U - rs->fade_in_rem) * (1.0f / 64.0f);
            s *= g;
            rs->fade_in_rem--;
        }
        dst[i] = s;
        rs->last_sample = s;
        ph += step;
        const uint32_t adv = (uint32_t)ph;
        cur_rd += adv;
        ph -= (float)adv;
    }
    rs->phase = ph;
    atomic_store_explicit(&r->rd, cur_rd, memory_order_release);
    return true;
}

void uac_audio_step_rx(TickType_t timeout)
{
    if (!s_initialized || s_rx_sem == NULL) {
        vTaskDelay(timeout > 0 ? timeout : 1);
        return;
    }
    (void)xSemaphoreTake(s_rx_sem, timeout);

    uac_host_device_handle_t h = NULL;
    uint8_t channels = 0;
    uint8_t bits = 0;
    uint8_t sub_bytes = 0;
    uint32_t gen = 0;

    portENTER_CRITICAL(&s_spinlock);
    if (s_rx.handle != NULL && s_rx.info.streaming && !s_rx.closing) {
        s_rx.io_in_flight++;
        h = s_rx.handle;
        channels = s_rx.info.channels;
        bits = s_rx.info.bit_resolution;
        sub_bytes = s_rx.info.subframe_size;
        gen = s_rx_stream_gen;
    }
    portEXIT_CRITICAL(&s_spinlock);

    if (h == NULL) {
        s_rx_rem_len = 0;
        return;
    }

    if (gen != s_rx_local_gen) {
        s_rx_local_gen = gen;
        s_rx_rem_len = 0;
    }

    const uint32_t frame_bytes = (uint32_t)channels * sub_bytes;
    if (frame_bytes > 0 && frame_bytes <= UAC_MAX_FRAME_BYTES) {
        uint8_t *raw = s_rx_io_buf;
        float *decoded = s_rx_decoded_buf;

        while (true) {
            bool abort_io = false;
            portENTER_CRITICAL(&s_spinlock);
            abort_io = s_rx.closing || !s_rx.info.streaming;
            portEXIT_CRITICAL(&s_spinlock);
            if (abort_io) {
                break;
            }

            if (s_rx_rem_len > 0) {
                memcpy(raw, s_rx_rem, s_rx_rem_len);
            }
            uint32_t bytes_read = 0;
            const esp_err_t r = uac_host_device_read(h, raw + s_rx_rem_len, UAC_IO_SCRATCH_BYTES, &bytes_read, 0);
            if (r != ESP_OK || bytes_read == 0) {
                break;
            }

            const uint32_t total = (uint32_t)s_rx_rem_len + bytes_read;
            const uint32_t whole_frames = total / frame_bytes;
            const uint32_t used_bytes = whole_frames * frame_bytes;
            s_rx_rem_len = (uint8_t)(total - used_bytes);
            if (s_rx_rem_len > 0) {
                memcpy(s_rx_rem, raw + used_bytes, s_rx_rem_len);
            }

            if (whole_frames > 0) {
                const int req_ch = atomic_load_explicit(&s_in_ch, memory_order_relaxed);
                const uint8_t ch_idx = (req_ch >= 2 && channels >= 2) ? 1U : 0U;
                const uint32_t ch_off = (uint32_t)ch_idx * sub_bytes;

                uint32_t done = 0;
                while (done < whole_frames) {
                    const uint32_t batch =
                        (whole_frames - done) > (48U * UAC_URB_PACKETS) ? (48U * UAC_URB_PACKETS) : (whole_frames - done);
                    for (uint32_t i = 0; i < batch; ++i) {
                        const uint8_t *fp = raw + (done + i) * frame_bytes + ch_off;
                        decoded[i] = unpack_pcm_sample(fp, bits, sub_bytes);
                    }
                    const bool routed = atomic_load_explicit(&s_rx_routed, memory_order_relaxed);
                    spsc_push_f32(&s_rx_ring, decoded, batch, routed);
                    done += batch;
                }
            }
        }
    }

    portENTER_CRITICAL(&s_spinlock);
    if (s_rx.io_in_flight > 0) {
        s_rx.io_in_flight--;
    }
    portEXIT_CRITICAL(&s_spinlock);
}

void uac_audio_step_tx(TickType_t timeout)
{
    if (!s_initialized || s_tx_sem == NULL) {
        vTaskDelay(timeout > 0 ? timeout : 1);
        return;
    }
    (void)xSemaphoreTake(s_tx_sem, timeout);

    uac_host_device_handle_t h = NULL;
    uint8_t channels = 0;
    uint8_t bits = 0;
    uint8_t sub_bytes = 0;
    uint32_t rate_hz = 0;
    uint32_t gen = 0;

    portENTER_CRITICAL(&s_spinlock);
    if (s_tx.handle != NULL && s_tx.info.streaming && !s_tx.closing) {
        s_tx.io_in_flight++;
        h = s_tx.handle;
        channels = s_tx.info.channels;
        bits = s_tx.info.bit_resolution;
        sub_bytes = s_tx.info.subframe_size;
        rate_hz = s_tx.info.sample_rate_hz;
        gen = s_tx_stream_gen;
    }
    portEXIT_CRITICAL(&s_spinlock);

    if (h == NULL) {
        s_tx_rs.primed = false;
        s_tx_rs.last_sample = 0.0f;
        return;
    }

    if (gen != s_tx_local_gen) {
        s_tx_local_gen = gen;
        memset(&s_tx_rs, 0, sizeof(s_tx_rs));
    }

    const uint32_t urb_frames = (rate_hz / 1000U) * UAC_URB_PACKETS;
    const uint32_t frame_bytes = (uint32_t)channels * sub_bytes;
    const uint32_t urb_bytes = urb_frames * frame_bytes;

    if (urb_frames > 0 && urb_bytes > 0 && urb_bytes <= UAC_IO_SCRATCH_BYTES) {
        float *mono = s_tx_mono_buf;
        uint8_t *raw = s_tx_io_buf;

        const bool routed = atomic_load_explicit(&s_tx_routed, memory_order_relaxed);
        if (routed) {
            (void)spsc_read_resampled_f32(&s_tx_ring, &s_tx_rs, mono, urb_frames, s_tx_rs.primed);
        } else {
            /* Drain any residual samples and keep USB DAC clocked with click-free silence while OUT=I2S. */
            s_tx_rs.primed = false;
            const uint32_t wr = atomic_load_explicit(&s_tx_ring.wr, memory_order_acquire);
            atomic_store_explicit(&s_tx_ring.rd, wr, memory_order_release);
            float s = s_tx_rs.last_sample;
            for (uint32_t i = 0; i < urb_frames; ++i) {
                s *= 0.90f;
                mono[i] = s;
            }
            s_tx_rs.last_sample = (s > -1.0e-6f && s < 1.0e-6f) ? 0.0f : s;
        }

        const float sw_gain = bits_to_f32(atomic_load_explicit(&s_tx_sw_gain_bits, memory_order_relaxed));
        memset(raw, 0, urb_bytes);
        for (uint32_t i = 0; i < urb_frames; ++i) {
            uint8_t sub[4] = {0};
            pack_pcm_subframe(mono[i] * sw_gain, sub, bits, sub_bytes);
            uint8_t *fp = raw + i * frame_bytes;
            memcpy(fp, sub, sub_bytes);
            if (channels >= 2) {
                /* In-phase dual-mono L = R on USB stereo/multi-channel outputs (Ch 3+ remain 0). */
                memcpy(fp + sub_bytes, sub, sub_bytes);
            }
        }

        (void)uac_host_device_write(h, raw, urb_bytes, pdMS_TO_TICKS(4));
    }

    portENTER_CRITICAL(&s_spinlock);
    if (s_tx.io_in_flight > 0) {
        s_tx.io_in_flight--;
    }
    portEXIT_CRITICAL(&s_spinlock);
}

void uac_audio_set_routing_active(bool rx_routed, bool tx_routed)
{
    atomic_store_explicit(&s_rx_routed, rx_routed, memory_order_relaxed);
    atomic_store_explicit(&s_tx_routed, tx_routed, memory_order_relaxed);
}

IRAM_ATTR bool uac_audio_read_rx_f32(float *mono_out, size_t frames)
{
    if (mono_out == NULL || frames == 0) {
        return false;
    }
    bool streaming = false;
    portENTER_CRITICAL(&s_spinlock);
    streaming = s_rx.info.streaming && !s_rx.closing;
    portEXIT_CRITICAL(&s_spinlock);

    if (!streaming) {
        s_rx_rs.primed = false;
        float s = s_rx_rs.last_sample;
        for (size_t i = 0; i < frames; ++i) {
            s *= 0.90f;
            mono_out[i] = s;
        }
        s_rx_rs.last_sample = (s > -1.0e-6f && s < 1.0e-6f) ? 0.0f : s;
        return false;
    }
    return spsc_read_resampled_f32(&s_rx_ring, &s_rx_rs, mono_out, frames, s_rx_rs.primed);
}

IRAM_ATTR void uac_audio_discard_rx(void)
{
    s_rx_rs.primed = false;
    s_rx_rs.last_sample = 0.0f;
    if (s_rx_ring.buf != NULL) {
        const uint32_t wr = atomic_load_explicit(&s_rx_ring.wr, memory_order_acquire);
        atomic_store_explicit(&s_rx_ring.rd, wr, memory_order_release);
    }
}

IRAM_ATTR void uac_audio_write_tx_f32(const float *mono_in, size_t frames)
{
    if (mono_in == NULL || frames == 0) {
        return;
    }
    bool streaming = false;
    portENTER_CRITICAL(&s_spinlock);
    streaming = s_tx.info.streaming && !s_tx.closing;
    portEXIT_CRITICAL(&s_spinlock);

    if (!streaming) {
        return;
    }
    spsc_push_f32(&s_tx_ring, mono_in, frames, true);
}

void uac_audio_set_input_channel(int ch_1_based)
{
    atomic_store_explicit(&s_in_ch, ch_1_based == 2 ? 2 : 1, memory_order_relaxed);
}

void uac_audio_set_output_volume(int vol_0_100)
{
    const int clamped = vol_0_100 < 0 ? 0 : (vol_0_100 > 100 ? 100 : vol_0_100);
    atomic_store_explicit(&s_out_vol, clamped, memory_order_relaxed);
    if (s_initialized) {
        const uac_evt_item_t ev = {.kind = UAC_EVT_APPLY_TX_VOL};
        push_event(&ev);
    }
}

void uac_audio_reset_stats(void)
{
    atomic_store_explicit(&s_rx_ring.underruns, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_rx_ring.overruns, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_tx_ring.underruns, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_tx_ring.overruns, 0U, memory_order_relaxed);
}

esp_err_t uac_audio_init(const uac_audio_config_t *cfg)
{
    if (cfg == NULL || cfg->sample_rate_hz == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_initialized) {
        return ESP_OK;
    }

    const uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT;
    s_rx_ring.buf = (float *)heap_caps_calloc(UAC_RING_FRAMES, sizeof(float), caps);
    s_tx_ring.buf = (float *)heap_caps_calloc(UAC_RING_FRAMES, sizeof(float), caps);
    s_mgr_mutex = xSemaphoreCreateMutex();
    s_rx_sem = xSemaphoreCreateBinary();
    s_tx_sem = xSemaphoreCreateBinary();
    if (s_rx_ring.buf == NULL || s_tx_ring.buf == NULL || s_mgr_mutex == NULL || s_rx_sem == NULL || s_tx_sem == NULL) {
        heap_caps_free(s_rx_ring.buf);
        heap_caps_free(s_tx_ring.buf);
        s_rx_ring.buf = NULL;
        s_tx_ring.buf = NULL;
        return ESP_ERR_NO_MEM;
    }

    s_cfg = *cfg;
    if (s_cfg.driver_rx_buf_bytes < 1536U) {
        s_cfg.driver_rx_buf_bytes = 3840U;
    }
    if (s_cfg.driver_tx_buf_bytes < 1536U) {
        s_cfg.driver_tx_buf_bytes = 3840U;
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
        case UAC_EVT_APPLY_TX_VOL: {
            uac_host_device_handle_t tx_h = NULL;
            portENTER_CRITICAL(&s_spinlock);
            if (s_tx.handle != NULL && s_tx.info.streaming && !s_tx.closing) {
                tx_h = s_tx.handle;
            }
            portEXIT_CRITICAL(&s_spinlock);
            if (tx_h != NULL) {
                apply_tx_volume_locked(tx_h);
            }
            break;
        }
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

    const uint32_t rx_wr = atomic_load_explicit(&s_rx_ring.wr, memory_order_acquire);
    const uint32_t rx_rd = atomic_load_explicit(&s_rx_ring.rd, memory_order_acquire);
    out->rx.ring_fill_frames = rx_wr - rx_rd;
    out->rx.underruns = atomic_load_explicit(&s_rx_ring.underruns, memory_order_relaxed);
    out->rx.overruns = atomic_load_explicit(&s_rx_ring.overruns, memory_order_relaxed);

    const uint32_t tx_wr = atomic_load_explicit(&s_tx_ring.wr, memory_order_acquire);
    const uint32_t tx_rd = atomic_load_explicit(&s_tx_ring.rd, memory_order_acquire);
    out->tx.ring_fill_frames = tx_wr - tx_rd;
    out->tx.underruns = atomic_load_explicit(&s_tx_ring.underruns, memory_order_relaxed);
    out->tx.overruns = atomic_load_explicit(&s_tx_ring.overruns, memory_order_relaxed);
}
