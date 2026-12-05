// SPDX-License-Identifier: MIT
#include "hantek_fx2.h"
#include "fx2_fw.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "usb/usb_host.h"

static const char *TAG = "hantek";

#define BULK_CHUNK 512
#define CAPTURE_MAX (512 * 1024)  // 512 KB PSRAM buffer for one capture

/* OpenHantek fixedSampleRates table (modelDSO6022.cpp): rate, id, index */
typedef struct { uint32_t rate; uint8_t id; uint8_t index; } rate_entry_t;
static const rate_entry_t k_rates[20] = {
    {100, 102, 0}, {200, 104, 1}, {500, 110, 2}, {1000, 120, 3},
    {2000, 140, 4}, {5000, 1, 5}, {10000, 1, 6}, {20000, 2, 7},
    {50000, 5, 8}, {100000, 10, 9}, {200000, 10, 10}, {500000, 10, 11},
    {1000000, 10, 12}, {2000000, 10, 13}, {5000000, 10, 14},
    {10000000, 10, 15}, {12000000, 12, 16}, {15000000, 15, 17},
    {24000000, 24, 18}, {48000000, 48, 19},
};
/* gain value per V/div index (20m,50m,100m,200m,500m,1V,2V,5V) + mV/digit */
static const uint8_t k_gain_val[8] = {10, 10, 10, 5, 2, 1, 1, 1};
static const float k_mv_per_digit[8] = {4, 4, 4, 8, 20, 40, 40, 40};

#define CTRL_INTERNAL       0xa0
#define CTRL_SETGAIN_CH1    0xe0
#define CTRL_SETGAIN_CH2    0xe1
#define CTRL_SETSAMPLERATE  0xe2
#define CTRL_STARTSAMPLING  0xe3
#define CTRL_SETNUMCHANNELS 0xe4
#define CTRL_SETCALFREQ     0xe6
#define VID_CYPRESS 0x04b4
#define VID_HANTEK  0x04b5
#define PID_6022    0x6022

typedef struct {
    usb_host_client_handle_t client;
    usb_device_handle_t dev;
    uint8_t bulk_ep;
    SemaphoreHandle_t done;
    volatile uint32_t xfer_status;
    uint8_t sample_idx, gain_idx, channels;
    uint8_t read_ch;    // channel the stats/wf inspect (1|2, needs channels>=2 for 2)
    uint32_t samplerate;
    uint8_t *cap_buf;
    size_t cap_len;
    volatile hantek_state_t state;
    volatile uint32_t last_vid_pid;
} hantek_ctx_t;

static hantek_ctx_t s_ctx = {
    .sample_idx = 9,   // default 100 kS/s
    .gain_idx = 5,     // default 1 V/div (gain 1)
    .channels = 1,     // single probe
    .read_ch = 1,      // stats inspect channel 1 by default
};

hantek_state_t hantek_state(void) { return s_ctx.state; }
uint32_t hantek_vid_pid(void) { return s_ctx.last_vid_pid; }

/* Deferred USB events (set in callback, handled in task context). */
static volatile bool s_new_dev_pending;
static volatile bool s_dev_gone_pending;
static volatile usb_device_handle_t s_dev_gone_hdl;
uint32_t hantek_current_samplerate(void) { return s_ctx.samplerate; }
uint8_t hantek_channels(void) { return s_ctx.channels; }
uint8_t hantek_read_channel(void) { return s_ctx.read_ch; }

int hantek_set_read_channel(uint8_t ch)
{
    if (ch < 1 || ch > 2) return -1;
    if (ch == 2 && s_ctx.channels < 2) {
        // need the interleaved 2-channel stream; reconfigure at the same
        // rate/gain with channels=2 (halves the per-channel rate).
        int rc = hantek_cfg_table(s_ctx.sample_idx, s_ctx.gain_idx, 2);
        if (rc != 0) return rc;
    }
    s_ctx.read_ch = ch;
    return 0;
}
const uint8_t *hantek_last_capture(void) { return s_ctx.cap_buf; }
size_t hantek_last_capture_len(void) { return s_ctx.cap_len; }

/* ---------------- low-level transfers (v6 API) ---------------- */

static void xfer_done_cb(usb_transfer_t *xfer)
{
    s_ctx.xfer_status = (uint32_t)xfer->status;
    xSemaphoreGive(s_ctx.done);
}

static void drain(void)
{
    while (xSemaphoreTake(s_ctx.done, 0) == pdTRUE) {}
}

/* Vendor control OUT with wValue as the argument register. */
static esp_err_t ctrl_out(usb_device_handle_t dev, uint8_t request,
                          uint16_t value, const uint8_t *data, size_t len)
{
    if (len > 48) return ESP_ERR_INVALID_SIZE;
    usb_transfer_t *xfer = NULL;
    esp_err_t err = usb_host_transfer_alloc(sizeof(usb_setup_packet_t) + len,
                                            0, &xfer);
    if (err != ESP_OK) return err;
    xfer->num_bytes = (int)(sizeof(usb_setup_packet_t) + len);
    xfer->device_handle = dev;
    xfer->bEndpointAddress = 0;
    xfer->callback = xfer_done_cb;
    usb_setup_packet_t *p = (usb_setup_packet_t *)xfer->data_buffer;
    p->bmRequestType = 0x40;
    p->bRequest = request;
    p->wValue = value;
    p->wIndex = 0;
    p->wLength = (uint16_t)len;
    if (len) memcpy(xfer->data_buffer + sizeof(usb_setup_packet_t), data, len);
    drain();
    err = usb_host_transfer_submit_control(s_ctx.client, xfer);
    if (err == ESP_OK) {
        if (xSemaphoreTake(s_ctx.done, pdMS_TO_TICKS(3000)) != pdTRUE)
            err = ESP_ERR_TIMEOUT;
        else if (s_ctx.xfer_status != (uint32_t)USB_TRANSFER_STATUS_COMPLETED)
            err = ESP_ERR_INVALID_RESPONSE;
    }
    usb_host_transfer_free(xfer);
    return err;
}

/* Bulk IN read (num_bytes must be a multiple of the endpoint MPS). */
static esp_err_t bulk_read(usb_device_handle_t dev, uint8_t ep,
                           uint8_t *buf, size_t len, size_t *got,
                           TickType_t wait)
{
    usb_transfer_t *xfer = NULL;
    esp_err_t err = usb_host_transfer_alloc(BULK_CHUNK, 0, &xfer);
    if (err != ESP_OK) return err;
    xfer->device_handle = dev;
    xfer->bEndpointAddress = ep;
    xfer->num_bytes = BULK_CHUNK;
    xfer->callback = xfer_done_cb;
    drain();
    err = usb_host_transfer_submit(xfer);
    if (err == ESP_OK) {
        if (xSemaphoreTake(s_ctx.done, wait) != pdTRUE) {
            // v6: flush pending transfers on the endpoint; the in-flight
            // transfer completes as CANCELED and gives the semaphore.
            usb_host_endpoint_flush(dev, ep);
            xSemaphoreTake(s_ctx.done, pdMS_TO_TICKS(300));
            err = ESP_ERR_TIMEOUT;
        } else if (s_ctx.xfer_status != (uint32_t)USB_TRANSFER_STATUS_COMPLETED) {
            err = ESP_ERR_INVALID_RESPONSE;
        } else {
            size_t n = (size_t)xfer->actual_num_bytes;
            if (n > len) n = len;
            memcpy(buf, xfer->data_buffer, n);
            *got = n;
        }
    }
    usb_host_transfer_free(xfer);
    return err;
}

/* ---------------- FX2LP firmware upload ---------------- */

static esp_err_t fx2_upload_fw(usb_device_handle_t dev)
{
    const uint8_t hold = 0x01;  // CPUCS (0xE600): hold CPU in reset
    const uint8_t run = 0x00;
    esp_err_t err = ctrl_out(dev, CTRL_INTERNAL, 0xE600, &hold, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CPUCS hold failed: %s", esp_err_to_name(err));
        return err;
    }
    for (int s = 0; s < FX2_FW_SEG_COUNT && err == ESP_OK; s++) {
        const fx2_fw_seg_t *seg = &fx2_fw_segments[s];
        for (int off = 0; off < seg->len; off += 48) {
            int chunk = seg->len - off;
            if (chunk > 48) chunk = 48;
            err = ctrl_out(dev, CTRL_INTERNAL, (uint16_t)(seg->addr + off),
                           seg->data + off, (size_t)chunk);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "fw seg %d off %d failed: %s", s, off,
                         esp_err_to_name(err));
                return err;
            }
        }
    }
    if (err != ESP_OK) return err;
    err = ctrl_out(dev, CTRL_INTERNAL, 0xE600, &run, 1);
    if (err == ESP_OK) ESP_LOGI(TAG, "firmware uploaded (%d segments)",
                                FX2_FW_SEG_COUNT);
    else ESP_LOGE(TAG, "CPUCS run failed: %s", esp_err_to_name(err));
    return err;
}

/* ---------------- configuration ---------------- */

int hantek_cfg_table(uint8_t sample_idx, uint8_t gain_idx, uint8_t channels)
{
    if (s_ctx.state != HANTEK_STATE_READY || !s_ctx.dev) return -1;
    if (sample_idx >= 20 || gain_idx >= 8 || (channels != 1 && channels != 2))
        return -2;
    const uint8_t gain[2] = {k_gain_val[gain_idx], gain_idx};
    const uint8_t rate[2] = {k_rates[sample_idx].id, k_rates[sample_idx].index};
    const uint8_t chans[1] = {channels};
    esp_err_t err = ctrl_out(s_ctx.dev, CTRL_SETGAIN_CH1, 0, gain, 2);
    if (err == ESP_OK) err = ctrl_out(s_ctx.dev, CTRL_SETGAIN_CH2, 0, gain, 2);
    if (err == ESP_OK) err = ctrl_out(s_ctx.dev, CTRL_SETNUMCHANNELS, 0, chans, 1);
    if (err == ESP_OK) err = ctrl_out(s_ctx.dev, CTRL_SETSAMPLERATE, 0, rate, 2);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "cfg failed: %s", esp_err_to_name(err));
        return -3;
    }
    s_ctx.sample_idx = sample_idx;
    s_ctx.gain_idx = gain_idx;
    s_ctx.channels = channels;
    s_ctx.samplerate = k_rates[sample_idx].rate;
    ESP_LOGI(TAG, "configured: %lu S/s, V/div idx %d (gain %d), %d ch",
             (unsigned long)s_ctx.samplerate, gain_idx, k_gain_val[gain_idx],
             channels);
    return 0;
}

int hantek_cal_output(uint8_t code)
{
    if (s_ctx.state != HANTEK_STATE_READY || !s_ctx.dev) return -1;
    const uint8_t payload[1] = {code};
    esp_err_t err = ctrl_out(s_ctx.dev, CTRL_SETCALFREQ, 0, payload, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "cal output failed: %s", esp_err_to_name(err));
        return -2;
    }
    ESP_LOGI(TAG, "cal output code %u set", code);
    return 0;
}

/* ---------------- capture ---------------- */

int hantek_capture(uint32_t ms, hantek_stats_t *stats, uint8_t *out,
                   size_t out_len)
{
    if (s_ctx.state != HANTEK_STATE_READY || !s_ctx.dev) return -1;
    if (!s_ctx.cap_buf) return -2;
    const uint8_t start = 0x01, stop = 0x00;
    esp_err_t err = ctrl_out(s_ctx.dev, CTRL_STARTSAMPLING, 0, &start, 1);
    if (err != ESP_OK) return -3;

    size_t total = 0;
    const int64_t t0 = esp_timer_get_time();
    const int64_t budget_us = (int64_t)ms * 1000;
    int64_t now_us = 0;
    do {
        size_t got = 0;
        esp_err_t e = bulk_read(s_ctx.dev, s_ctx.bulk_ep,
                                s_ctx.cap_buf + total, BULK_CHUNK, &got,
                                pdMS_TO_TICKS(150));
        if (e == ESP_OK && got > 0) {
            total += got;
            if (total + BULK_CHUNK > CAPTURE_MAX) break;
        } else if (e == ESP_ERR_TIMEOUT) {
            // keep trying within the budget
        } else if (e != ESP_OK) {
            ctrl_out(s_ctx.dev, CTRL_STARTSAMPLING, 0, &stop, 1);
            return -4;
        }
        now_us = esp_timer_get_time() - t0;
    } while (now_us < budget_us);
    ctrl_out(s_ctx.dev, CTRL_STARTSAMPLING, 0, &stop, 1);

    s_ctx.cap_len = total;
    if (out && out_len) {
        size_t n = total < out_len ? total : out_len;
        memcpy(out, s_ctx.cap_buf, n);
    }
    if (stats && total) {
        const size_t stride = s_ctx.channels;
        const size_t off = (s_ctx.read_ch == 2 && stride >= 2) ? 1 : 0;
        uint8_t mn = 255, mx = 0;
        uint64_t acc = 0;
        size_t n = 0;
        for (size_t i = off; i < total; i += stride) {
            uint8_t v = s_ctx.cap_buf[i];
            if (v < mn) mn = v;
            if (v > mx) mx = v;
            acc += v;
            n++;
        }
        stats->samples = (uint32_t)n;
        stats->min_raw = mn;
        stats->max_raw = mx;
        stats->mean_raw = (float)acc / (float)n;
        const float mvd = k_mv_per_digit[s_ctx.gain_idx];
        stats->vpp_mv = (float)(mx - mn) * mvd;
        stats->mean_mv = (stats->mean_raw - 128.0f) * mvd;
        stats->duration_us = (uint64_t)(now_us > 0 ? now_us : 1);
        // Hysteresis frequency counter (Schmitt-style): naive mean-crossing
        // counting fires on noise and reads kHz on a 1 kHz test point.
        // Count only full low->high swings through a 25%-of-Vpp window.
        float hyst = (float)(mx - mn) * 0.25f;
        if (hyst < 2.0f) hyst = 2.0f;
        const float hi = stats->mean_raw + hyst;
        const float lo = stats->mean_raw - hyst;
        uint32_t rising = 0;
        int state = 0;  // 0 unknown, 1 high, -1 low
        for (size_t i = off; i < total; i += stride) {
            uint8_t v = s_ctx.cap_buf[i];
            if (state != 1 && v > hi) {
                if (state == -1) rising++;
                state = 1;
            } else if (state != -1 && v < lo) {
                state = -1;
            }
        }
        stats->freq_hz = (float)rising * 1e6f / (float)stats->duration_us;
        stats->eff_rate_hz =
            (uint32_t)((float)stats->samples * 1e6f /
                       (float)stats->duration_us);
    }
    return 0;
}

/* ---------------- attach / detach ---------------- */

static void find_bulk_in(usb_device_handle_t dev)
{
    const usb_config_desc_t *cfg = NULL;
    s_ctx.bulk_ep = 0;
    if (usb_host_get_active_config_descriptor(dev, &cfg) != ESP_OK) return;
    int offset = 0;
    const usb_intf_desc_t *ifc = NULL;
    while ((ifc = usb_parse_interface_descriptor(cfg, 0, 0, &offset)) != NULL) {
        int ep_off = 0, idx = 0;
        const usb_ep_desc_t *ep;
        while ((ep = usb_parse_endpoint_descriptor_by_index(
                    ifc, idx++, cfg->wTotalLength, &ep_off)) != NULL) {
            if ((ep->bmAttributes & 0x03) == USB_BM_ATTRIBUTES_XFER_BULK &&
                (ep->bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK)) {
                s_ctx.bulk_ep = ep->bEndpointAddress;
                return;
            }
        }
    }
}

static void probe_address(uint8_t addr, bool from_event)
{
    usb_device_handle_t dev = NULL;
    const usb_device_desc_t *desc = NULL;
    if (usb_host_device_open(s_ctx.client, addr, &dev) != ESP_OK) return;
    if (usb_host_get_device_descriptor(dev, &desc) != ESP_OK) {
        usb_host_device_close(s_ctx.client, dev);
        return;
    }
    const uint16_t vid = desc->idVendor, pid = desc->idProduct;
    s_ctx.last_vid_pid = ((uint32_t)vid << 16) | pid;
    ESP_LOGI(TAG, "device %04x:%04x addr=%u (%s)", vid, pid, addr,
             from_event ? "event" : "poll");
    if (vid == VID_CYPRESS && pid == PID_6022) {
        s_ctx.state = HANTEK_STATE_BOOTLOADING;
        esp_err_t err = fx2_upload_fw(dev);
        // Release the pre-firmware handle so the re-enumerated 04b5:6022
        // device generates a clean NEW_DEV event (leaked handle = the
        // re-enum was never delivered).
        usb_host_device_close(s_ctx.client, dev);
        s_ctx.state = HANTEK_STATE_NO_DEVICE;
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "fw upload failed: %s", esp_err_to_name(err));
        } else {
            ESP_LOGI(TAG, "fw uploaded, waiting for re-enumeration");
        }
    } else if (vid == VID_HANTEK && pid == PID_6022) {
        if (s_ctx.dev) {
            usb_host_device_close(s_ctx.client, dev);
            return;
        }
        find_bulk_in(dev);
        if (!s_ctx.bulk_ep) {
            ESP_LOGE(TAG, "no bulk IN endpoint");
            usb_host_device_close(s_ctx.client, dev);
            return;
        }
        if (usb_host_interface_claim(s_ctx.client, dev, 0, 0) != ESP_OK) {
            ESP_LOGE(TAG, "interface claim failed");
            usb_host_device_close(s_ctx.client, dev);
            return;
        }
        s_ctx.dev = dev;
        s_ctx.state = HANTEK_STATE_READY;
        ESP_LOGI(TAG, "scope ready (bulk EP 0x%02x)", s_ctx.bulk_ep);
        if (hantek_cfg_table(s_ctx.sample_idx, s_ctx.gain_idx, s_ctx.channels) != 0)
            ESP_LOGW(TAG, "initial config failed");
    } else {
        usb_host_device_close(s_ctx.client, dev);
    }
}

/* Deferred disconnect handling (runs in task context, not the callback). */
static void handle_dev_gone(void)
{
    if (!s_dev_gone_pending) return;
    s_dev_gone_pending = false;
    if (s_dev_gone_hdl == s_ctx.dev) {
        usb_host_interface_release(s_ctx.client, s_ctx.dev, 0);
        usb_host_device_close(s_ctx.client, s_ctx.dev);
        s_ctx.dev = NULL;
        s_ctx.state = HANTEK_STATE_NO_DEVICE;
        ESP_LOGW(TAG, "scope disconnected");
    }
}

static void client_event_cb(const usb_host_client_event_msg_t *event, void *arg)
{
    (void)arg;
    switch (event->event) {
    case USB_HOST_CLIENT_EVENT_NEW_DEV:
        // Never probe from inside the event dispatch: closing/opening
        // devices in the callback context crashed the node (silent OTA
        // rollback). Record and let the task loop do all USB work.
        s_new_dev_pending = true;
        break;
    case USB_HOST_CLIENT_EVENT_DEV_GONE:
        s_dev_gone_hdl = event->dev_gone.dev_hdl;
        s_dev_gone_pending = true;
        break;
    default:
        break;
    }
}

void hantek_init(void)
{
    s_ctx.done = xSemaphoreCreateBinary();
    s_ctx.cap_buf = (uint8_t *)heap_caps_malloc(CAPTURE_MAX, MALLOC_CAP_SPIRAM);
    s_ctx.samplerate = k_rates[s_ctx.sample_idx].rate;
    ESP_LOGI(TAG, "capture buffer: %s",
             s_ctx.cap_buf ? "512K PSRAM ok" : "ALLOC FAILED");
}

/* ---------------- driver task ---------------- */

/* ---------------- driver tasks ---------------- */

/* Event dispatcher: completion callbacks are invoked from
 * usb_host_client_handle_events(), so this task must NEVER block on
 * transfer semaphores — that deadlocks every transfer (the worker task
 * does the probing/uploading instead). */
void hantek_task(void *arg)
{
    (void)arg;
    usb_host_client_config_t cc = {
        .is_synchronous = false,
        .max_num_event_msg = 5,
        .async = { .client_event_callback = client_event_cb, .callback_arg = NULL },
    };
    ESP_ERROR_CHECK(usb_host_client_register(&cc, &s_ctx.client));
    ESP_LOGI(TAG, "client registered; waiting for Hantek 6022BE");
    while (1) {
        usb_host_client_handle_events(s_ctx.client, portMAX_DELAY);
    }
}

/* USB worker: polls the bus and drives the FX2 firmware upload. Runs in its
 * own task so transfer completion callbacks (dispatched by hantek_task)
 * can fire while this task waits on the transfer semaphores. */
void hantek_worker_task(void *arg)
{
    (void)arg;
    uint8_t addrs[8];
    int n_dev = 0;
    const uint32_t start_ms = (uint32_t)(esp_timer_get_time() / 1000);
    uint32_t last_poll_ms = 0;
    int last_count = -1;
    vTaskDelay(pdMS_TO_TICKS(15000));  // let the boot settle first
    while (1) {
        handle_dev_gone();
        if (s_ctx.state == HANTEK_STATE_READY) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        (void)now_ms; (void)start_ms; (void)last_poll_ms;
        if (usb_host_device_addr_list_fill(
                (int)sizeof(addrs), addrs, &n_dev) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(3000));
            continue;
        }
        if (n_dev != last_count) {
            last_count = n_dev;
            ESP_LOGI(TAG, "poll: %d device(s), state=%d", n_dev,
                     (int)s_ctx.state);
        }
        for (int i = 0; i < n_dev; i++) {
            if (s_ctx.state == HANTEK_STATE_READY) break;
            probe_address(addrs[i], false);
        }
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}
