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
#include "driver/ledc.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "usb/usb_host.h"

static const char *TAG = "hantek";

#define BULK_CHUNK 512
#define READ_TS_MAX (CAPTURE_MAX / BULK_CHUNK)  /* per-read log capacity */
#define CAPTURE_MAX (512 * 1024)  // 512 KB PSRAM buffer for one capture

/* OpenHantek fixedSampleRates table (modelDSO6022.cpp): rate, id, index */
typedef struct { uint32_t rate; uint8_t id; uint8_t index; } rate_entry_t;
/* TRUE samplerate table, verified 2026-12-12 over direct USB (pc_rates_sweep):
 * the fw rate code's first byte IS the rate in MS/s (1,2,5,10,24,48), and for
 * sub-MS/s rates 100+n -> n x 10 kS/s (102->20k, 104->40k, 110->100k, 120->200k,
 * 140->400k). The second byte is a sequence tag, not a rate selector. The old
 * table (a wrong OpenHantek mapping) was off by up to 100x - e.g. idx9 code
 * [10,9] really streams 10 MS/s, which is why the FIFO fragmented at any host
 * pace below ~10 MB/s and f scattered several percent per window. */
#define HANTEK_RATE_COUNT 11
static const rate_entry_t k_rates[HANTEK_RATE_COUNT] = {
    {20000, 102, 0},   {40000, 104, 1},   {100000, 110, 2},
    {200000, 120, 3},  {400000, 140, 4},  {1000000, 1, 6},
    {2000000, 2, 7},   {5000000, 5, 8},   {10000000, 10, 9},
    {24000000, 24, 0}, {48000000, 48, 0},
};
/* True per-channel stream rates, measured 2026-12-12 over direct USB
 * (pc_truth/pc_rates_sweep: tight-loop LSQ on a fresh stream, 0.02-0.7%
 * spread for idx0..8; idx9/idx10 measured on a fragmented laptop path,
 * +-3%). Same hex fw as embedded here, so they hold for this build.
 * NVS overrides (scope.rcal / cal_load) still win over these. */
static const uint32_t k_true_rates[HANTEK_RATE_COUNT] = {
    20000, 40000, 99982, 200080, 400200, 1000099, 2000194, 4999553,
    9895076, 21740000, 36880000,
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
    float mv_per_digit; // calibrated mV/digit for the current gain
    uint8_t *cap_buf;
    size_t cap_len;
    /* Bulk IN read size per transfer (runtime-tunable via scope.rd).
     * History note (06.12): the old "FX2 re-serves stale FIFO blocks"
     * theory is REFUTED - hantek_dup_scan() found zero byte-identical
     * blocks in the live stream; the observed "dup factor" was the
     * laptop reader's own throttled loop. rd=512 stays the default as
     * the thoroughly validated mode; bigger sizes stay available for
     * experiments via scope.rd. */
    size_t rd_chunk;
    volatile hantek_state_t state;
    volatile uint32_t last_vid_pid;
} hantek_ctx_t;

/* Bulk IN endpoints the current device descriptor exposes (probe fills). */
static uint8_t s_bulk_eps[4];
static size_t s_bulk_ep_count;
static hantek_stats_t s_last_stats;

static hantek_ctx_t s_ctx = {
    .sample_idx = 3,   // default 200 kS/s - the precision mode: the
                      // stream is always fresh on this host and every
                      // period lands on 200.0 samples of a kHz square
    .gain_idx = 5,     // default 1 V/div (gain 1)
    .channels = 1,     // single probe
    .read_ch = 1,      // stats inspect channel 1 by default
};
/* Per-read delivery log for the least-squares rate fit (PSRAM,
 * allocated in hantek_init; NULL-checked use is unnecessary because
 * captures only run after init). */
static int64_t *s_read_ts;
static size_t *s_read_cum;

/* Calibrated mV/digit: defaults from the table, refined by scope.vcal
 * (persisted in NVS per gain index). */
static float s_mv_digit[8];
/* Crystal-true S/s per sample_idx, calibrated once against the scope's
 * crystal-derived cal output (scope.rcal). 0 = not calibrated (LSQ used). */
static uint32_t s_rate_cal[HANTEK_RATE_COUNT];

static void cal_load(void)
{
    for (int g = 0; g < 8; g++) s_mv_digit[g] = k_mv_per_digit[g];
    nvs_handle_t h;
    if (nvs_open("hantek", NVS_READONLY, &h) != ESP_OK) return;
    for (int g = 0; g < 8; g++) {
        char key[8];
        snprintf(key, sizeof(key), "mvd%d", g);
        uint32_t mvx16 = 0;
        if (nvs_get_u32(h, key, &mvx16) == ESP_OK && mvx16) {
            s_mv_digit[g] = (float)(mvx16) / 16.0f;
        }
    }
    for (int i = 0; i < HANTEK_RATE_COUNT; i++) {
        char key[8];
        snprintf(key, sizeof(key), "sr%d", i);
        uint32_t sr = 0;
        if (nvs_get_u32(h, key, &sr) == ESP_OK && sr) {
            s_rate_cal[i] = sr;
        }
    }
    nvs_close(h);
}

static void cal_store(uint8_t gain_idx, float mv_per_digit)
{
    nvs_handle_t h;
    if (nvs_open("hantek", NVS_READWRITE, &h) != ESP_OK) return;
    char key[8];
    snprintf(key, sizeof(key), "mvd%d", gain_idx);
    uint32_t mvx16 = (uint32_t)(mv_per_digit * 16.0f + 0.5f);
    if (mvx16) (void)nvs_set_u32(h, key, mvx16);
    (void)nvs_commit(h);
    nvs_close(h);
}

float hantek_mv_per_digit(void)
{
    return s_mv_digit[s_ctx.gain_idx < 8 ? s_ctx.gain_idx : 0];
}

/* scope.vcal helper: measure the current input's Vpp in raw digits and
 * store a corrected mV/digit for the active gain so later reports match
 * the reference amplitude (e.g. the 2.00 Vp-p cal output). */
int hantek_vcal(float reference_mvpp, float *digits_out)
{
    if (reference_mvpp <= 0.0f) return -1;
    if (s_ctx.state != HANTEK_STATE_READY || !s_ctx.dev) return -2;
    hantek_stats_t st;
    /* Long window: settle-skip + percentiles need data, and the reference
     * amplitude must be measured on the clean steady signal. */
    int rc = hantek_capture(2000, &st, NULL, 0);
    if (rc != 0) return rc - 10;
    if (st.max_raw <= st.min_raw) return -3;
    float raw_vpp = (float)(st.max_raw - st.min_raw);
    float mvd = reference_mvpp / raw_vpp;
    if (mvd <= 0.0f || mvd > 1000.0f) return -4;
    cal_store(s_ctx.gain_idx, mvd);
    s_mv_digit[s_ctx.gain_idx] = mvd;
    s_ctx.mv_per_digit = mvd;
    if (digits_out) *digits_out = raw_vpp;
    return 0;
}

int hantek_rate_cal(float true_hz, uint32_t *lsq_out)
{
    if (true_hz < 10.0f || true_hz > 500000.0f) return -1;
    if (s_ctx.state != HANTEK_STATE_READY || !s_ctx.dev) return -2;
    hantek_stats_t st;
    int rc = hantek_capture(1000, &st, NULL, 0);
    if (rc != 0) return rc - 10;
    if (st.freq_hz <= 0.0f || st.edge_count < 8) return -3;
    /* Pure counting: samples-per-cycle comes from the edge span, so the
     * true stream rate = lsq_rate * true_f / measured_f. With the cal
     * output being crystal-derived, this pins the rate to crystal
     * accuracy and every later capture inherits it from NVS. */
    double r_true = (double)st.eff_rate_hz * (double)true_hz
                    / (double)st.freq_hz;
    if (r_true < 1000.0 || r_true > 60000000.0) return -4;
    uint8_t idx = s_ctx.sample_idx < HANTEK_RATE_COUNT ? s_ctx.sample_idx : 0;
    s_rate_cal[idx] = (uint32_t)(r_true + 0.5);
    nvs_handle_t h;
    if (nvs_open("hantek", NVS_READWRITE, &h) == ESP_OK) {
        char key[8];
        snprintf(key, sizeof(key), "sr%d", idx);
        (void)nvs_set_u32(h, key, s_rate_cal[idx]);
        (void)nvs_commit(h);
        nvs_close(h);
    }
    if (lsq_out) *lsq_out = (uint32_t)st.eff_rate_hz;
    return 0;
}

int hantek_rate_cal_clear(void)
{
    uint8_t idx = s_ctx.sample_idx < HANTEK_RATE_COUNT ? s_ctx.sample_idx : 0;
    s_rate_cal[idx] = 0;
    nvs_handle_t h;
    if (nvs_open("hantek", NVS_READWRITE, &h) == ESP_OK) {
        char key[8];
        snprintf(key, sizeof(key), "sr%d", idx);
        (void)nvs_erase_key(h, key);
        (void)nvs_commit(h);
        nvs_close(h);
    }
    return 0;
}

/* Crystal-derived test output on GPIO 4 (scope.test): a precise reference
 * for rate calibration (scope.rcal) - the APB/xtal-clocked LEDC square wave
 * is orders of magnitude more stable than the scope's RC cal output. */
#define TEST_OUT_GPIO 4
static bool s_test_out_init;

int hantek_test_output(uint32_t hz)
{
    if (hz == 0) {
        if (s_test_out_init) {
            ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        }
        return 0;
    }
    if (hz < 10 || hz > 200000) return -1;
    if (!s_test_out_init) {
        ledc_timer_config_t timer = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .timer_num = LEDC_TIMER_0,
            .duty_resolution = LEDC_TIMER_10_BIT,
            .freq_hz = hz,
            .clk_cfg = LEDC_AUTO_CLK,
        };
        int rc = ledc_timer_config(&timer);
        if (rc != 0) return rc - 10;
        ledc_channel_config_t channel = {
            .gpio_num = TEST_OUT_GPIO,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = LEDC_CHANNEL_0,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 512,  /* 50 % */
            .hpoint = 0,
        };
        rc = ledc_channel_config(&channel);
        if (rc != 0) return rc - 20;
        s_test_out_init = true;
        return 0;
    }
    return ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, hz);
}

int hantek_rate_set(uint32_t sps)
{
    uint8_t idx = s_ctx.sample_idx < HANTEK_RATE_COUNT ? s_ctx.sample_idx : 0;
    if (sps == 0) return hantek_rate_cal_clear();
    if (sps < 1000 || sps > 60000000) return -1;
    s_rate_cal[idx] = sps;
    nvs_handle_t h;
    if (nvs_open("hantek", NVS_READWRITE, &h) == ESP_OK) {
        char key[8];
        snprintf(key, sizeof(key), "sr%d", idx);
        (void)nvs_set_u32(h, key, sps);
        (void)nvs_commit(h);
        nvs_close(h);
    }
    return 0;
}

hantek_state_t hantek_state(void) { return s_ctx.state; }
uint32_t hantek_vid_pid(void) { return s_ctx.last_vid_pid; }

/* Deferred USB events (set in callback, handled in task context). */
static volatile bool s_new_dev_pending;
static volatile bool s_dev_gone_pending;
static volatile usb_device_handle_t s_dev_gone_hdl;
uint32_t hantek_current_samplerate(void) { return s_ctx.samplerate; }
uint8_t hantek_gain_idx(void) { return s_ctx.gain_idx; }
uint8_t hantek_channels(void) { return s_ctx.channels; }
uint8_t hantek_read_channel(void) { return s_ctx.read_ch; }

size_t hantek_rd_chunk(void) { return s_ctx.rd_chunk; }

int hantek_set_rd_chunk(size_t bytes)
{
    /* Manual override (multiple of the 512B endpoint MPS, 512..16384).
     * hantek_cfg_table auto-picks a size that fills in <= ~50 ms at the
     * current rate; use this only for live experiments. */
    if (bytes < 512 || bytes > 16384 || (bytes % 512) != 0) return -1;
    s_ctx.rd_chunk = bytes;
    return 0;
}

uint8_t hantek_bulk_ep(void) { return s_ctx.bulk_ep; }

int hantek_set_bulk_ep(uint8_t addr)
{
    /* Runtime A/B between the fw's bulk IN endpoints: only addresses the
     * device descriptor actually exposes are accepted. */
    for (size_t i = 0; i < s_bulk_ep_count; i++) {
        if (s_bulk_eps[i] == addr) {
            s_ctx.bulk_ep = addr;
            return 0;
        }
    }
    return -1;
}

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
const hantek_stats_t *hantek_last_stats(void) { return &s_last_stats; }

size_t hantek_dup_scan(uint32_t *adj, uint32_t *d2, uint32_t *d3, uint32_t *blocks)
{
    *adj = *d2 = *d3 = *blocks = 0;
    if (!s_ctx.cap_buf || s_ctx.cap_len < 512) return 0;
    const size_t n = s_ctx.cap_len / 512;
    const uint8_t *b = s_ctx.cap_buf;
    for (size_t i = 1; i < n; i++) {
        if (memcmp(b + (i - 1) * 512, b + i * 512, 512) == 0) (*adj)++;
        if (i >= 2 && memcmp(b + (i - 2) * 512, b + i * 512, 512) == 0) (*d2)++;
        if (i >= 3 && memcmp(b + (i - 3) * 512, b + i * 512, 512) == 0) (*d3)++;
    }
    *blocks = (uint32_t)n;
    return s_ctx.cap_len;
}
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
    esp_err_t err = usb_host_transfer_alloc(len, 0, &xfer);
    if (err != ESP_OK) return err;
    xfer->device_handle = dev;
    xfer->bEndpointAddress = ep;
    xfer->num_bytes = len;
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
    if (sample_idx >= HANTEK_RATE_COUNT || gain_idx >= 8
        || (channels != 1 && channels != 2))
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
    /* Auto-tune the bulk read size so one transfer fills in <= ~50 ms
     * (the read timeout is 150 ms): big reads sustain the true stream
     * pace (small reads cap the host at ~0.9 MB/s and fragment anything
     * faster); at low rates a too-big read would hit the timeout. */
    {
        size_t want = (size_t)s_ctx.samplerate * (size_t)channels / 20;
        want = (want + 511) & ~(size_t)511;
        if (want < 512) want = 512;
        if (want > 16384) want = 16384;
        s_ctx.rd_chunk = want;
    }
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
    /* Per-read (timestamp, cumulative bytes) log: read delivery is bursty
     * (USB host scheduling under WiFi/mesh load), so any two-point rate
     * measurement jitters by whole percent. A least-squares slope over all
     * reads averages the delivery phase noise out and recovers the
     * crystal-locked stream rate. */
    uint32_t reads = 0;
    const size_t chunk =
        (s_ctx.rd_chunk >= 512 && s_ctx.rd_chunk <= 16384) ? s_ctx.rd_chunk : 512;
    /* NOTE(v18): open-loop pacing to the FX2 production rate was tried and
     * reverted - any average read-rate mismatch accumulates (early polls
     * return stale duplicates, late polls overflow the endpoint FIFO and
     * corrupt the stream). The tight loop with the per-capture LSQ rate
     * estimate keeps f honest (the duplication factor cancels inside
     * f = edges * rate / span because both sides scale together).
     * NOTE(v22, 2026-12-12): the truth from the direct-USB sweep - the
     * old rate table was wrong (idx9 was really 10 MS/s, not 100 kS/s),
     * so every read loop fragmented the stream: 512B reads cap the host
     * near ~0.9 MB/s and anything above that pace overflows the endpoint
     * FIFO. Fresh-stream captures need true_rate <= host pace; the
     * auto-rd (big transfers) raises the sustainable pace accordingly.
     * Runtime-tunable via `scope.rd` for live A/B. */
    do {
        size_t got = 0;
        esp_err_t e = bulk_read(s_ctx.dev, s_ctx.bulk_ep,
                                s_ctx.cap_buf + total, chunk, &got,
                                pdMS_TO_TICKS(150));
        if (e == ESP_OK && got > 0) {
            total += got;
            if (reads < READ_TS_MAX) {
                s_read_ts[reads] = esp_timer_get_time() - t0;
                s_read_cum[reads] = total;
                reads++;
            }
            if (total + chunk > CAPTURE_MAX) break;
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
        /* Stale-FIFO guard: the first bytes after STARTSAMPLING can carry
         * leftovers from the previous capture (possibly a different signal
         * or USB pipeline filler) and would inflate min/max. Statistics use
         * the settled stream; the raw buffer (waveform view) stays intact. */
        const size_t skip = (total > 16384) ? 4096 : 0;
        uint32_t hist[256] = {0};
        uint64_t acc = 0;
        size_t n = 0;
        for (size_t i = off + skip; i < total; i += stride) {
            uint8_t v = s_ctx.cap_buf[i];
            hist[v]++;
            acc += v;
            n++;
        }
        /* Mode-based extremes: the dominant level of each half of the
         * histogram. For square waves these are the plateaus, for sines the
         * slow-moving peaks - both immune to ringing tails and independent
         * of window length (the old percentile trim depth scaled with n
         * and made Vpp wobble between capture lengths). */
        uint8_t mn = 0, mx = 0;
        const int mid = n ? (int)(acc / n) : 128;
        uint32_t best_lo = 0, best_hi = 0;
        for (int v = 0; v <= mid && v < 256; v++) {
            if (hist[v] > best_lo) { best_lo = hist[v]; mn = (uint8_t)v; }
        }
        for (int v = 255; v > mid && v >= 0; v--) {
            if (hist[v] > best_hi) { best_hi = hist[v]; mx = (uint8_t)v; }
        }
        if (best_lo == 0 && best_hi == 0) {
            mn = mx = (uint8_t)(mid & 0xFF);  /* flat signal: Vpp = 0 */
        } else if (best_hi == 0) {
            mx = mn;
        }
        stats->samples = (uint32_t)n;
        stats->min_raw = mn;
        stats->max_raw = mx;
        stats->mean_raw = (float)acc / (float)n;
        const float mvd = s_mv_digit[s_ctx.gain_idx < 8 ? s_ctx.gain_idx : 0];
        stats->vpp_mv = (float)(mx - mn) * mvd;
        stats->mean_mv = (stats->mean_raw - 128.0f) * mvd;
        stats->duration_us = (uint64_t)(now_us > 0 ? now_us : 1);
        /* eff rate: least-squares slope of cumulative bytes vs arrival
         * time over all recorded reads; falls back to the coarse
         * total/duration estimate for very short captures. */
        if (reads >= 16) {
            double st = 0.0, sn = 0.0;
            for (uint32_t i = 0; i < reads; i++) {
                st += (double)s_read_ts[i];
                sn += (double)s_read_cum[i];
            }
            double mt = st / reads, mn_ = sn / reads;
            double s_tt = 0.0, s_tn = 0.0;
            for (uint32_t i = 0; i < reads; i++) {
                double dt = (double)s_read_ts[i] - mt;
                double dn = (double)s_read_cum[i] - mn_;
                s_tt += dt * dt;
                s_tn += dt * dn;
            }
            if (s_tt > 1.0) {
                stats->eff_rate_hz =
                    (uint32_t)((s_tn / s_tt) * 1e6 / (double)stride);
            } else {
                stats->eff_rate_hz =
                    (uint32_t)(((float)(total / stride) * 1e6f) /
                               (float)stats->duration_us);
            }
        } else {
            stats->eff_rate_hz =
                (uint32_t)(((float)(total / stride) * 1e6f) /
                           (float)stats->duration_us);
        }
        /* Crystal-true rate (compiled pin or scope.rcal NVS override)
         * wins ONLY when the live stream keeps up: a fresh stream
         * measures within a few percent of the pinned true rate; a
         * fragmented one (host pace < production) reads low, and pinning
         * there would bias f the other way - keep the LSQ estimate
         * (its dup/stretch error partially cancels in f=e*r/span). */
        {
            const uint32_t pinned = s_rate_cal[s_ctx.sample_idx];
            if (pinned) {
                uint32_t dev = stats->eff_rate_hz > pinned
                    ? stats->eff_rate_hz - pinned
                    : pinned - stats->eff_rate_hz;
                if ((uint64_t)dev * 100ULL <= (uint64_t)pinned * 3ULL) {
                    stats->eff_rate_hz = pinned;
                } else {
                    ESP_LOGW(TAG, "rate pin rejected (fragmented?): "
                             "lsq=%lu pinned=%lu",
                             (unsigned long)stats->eff_rate_hz,
                             (unsigned long)pinned);
                }
            }
        }
        // Hysteresis cycle counter with sub-sample edge interpolation.
        // Frequency estimator = MEDIAN OF PERIODS with a spike filter
        // (2026-12-12 raw-dump forensics: at faster rates a few glitch
        // edges - double crossings / missed cycles - bias the classic
        // (edges-1)/(last-first) span formula by a whole percent; the
        // median period is immune to sparse outliers and matches the
        // raw-decode truth at every rate).
        float hyst = (float)(mx - mn) * 0.25f;
        if (hyst < 2.0f) hyst = 2.0f;
        const float hi = stats->mean_raw + hyst;
        const float lo = stats->mean_raw - hyst;
        uint32_t edges = 0;
        double first_edge = 0.0, last_edge = 0.0;
        static double s_edge_x[1024];
        uint32_t estore = 0;
        int state = 0;  // 0 unknown, 1 high, -1 low
        float prev = 0.0f;
        for (size_t idx = 0; idx < stats->samples; idx++) {
            size_t i = off + skip + idx * stride;
            if (i >= total) break;
            float v = s_ctx.cap_buf[i];
            if (state != 1 && v > hi) {
                if (state == -1 && v > prev) {
                    // rising edge between idx-1 and idx
                    double x = (double)(idx - 1) +
                              (hi - (double)prev) / ((double)v - (double)prev);
                    if (edges == 0) first_edge = x;
                    last_edge = x;
                    if (estore < 1024) s_edge_x[estore++] = x;
                    edges++;
                }
                state = 1;
            } else if (state != -1 && v < lo) {
                state = -1;
            }
            prev = v;
        }
        stats->freq_hz = 0.0f;
        if (estore >= 4) {
            /* periods between consecutive stored edges - computed in
             * place over s_edge_x (no extra buffers: the worker stack
             * stays untouched) */
            uint32_t np = estore - 1;
            for (uint32_t i = 0; i < np; i++)
                s_edge_x[i] = s_edge_x[i + 1] - s_edge_x[i];
            /* coarse median from up to 129 subsampled periods */
            double coarse[129];
            const uint32_t cstep = np > 129 ? np / 129 + 1 : 1;
            uint32_t cn = 0;
            for (uint32_t i = 0; i < np && cn < 129; i += cstep)
                coarse[cn++] = s_edge_x[i];
            for (uint32_t i = 1; i < cn; i++) {
                double key = coarse[i];
                uint32_t j = i;
                while (j > 0 && coarse[j - 1] > key) {
                    coarse[j] = coarse[j - 1];
                    j--;
                }
                coarse[j] = key;
            }
            const double m0 = coarse[cn / 2];
            /* spike filter in place: keep periods in [0.5, 2] x m0 */
            uint32_t kn = 0;
            for (uint32_t i = 0; i < np; i++) {
                const double v = s_edge_x[i];
                if (v >= 0.5 * m0 && v <= 2.0 * m0)
                    s_edge_x[kn++] = v;
            }
            if (kn >= 3) {
                for (uint32_t i = 1; i < kn; i++) {
                    double key = s_edge_x[i];
                    uint32_t j = i;
                    while (j > 0 && s_edge_x[j - 1] > key) {
                        s_edge_x[j] = s_edge_x[j - 1];
                        j--;
                    }
                    s_edge_x[j] = key;
                }
                const double med = s_edge_x[kn / 2];
                if (med > 0.5)
                    stats->freq_hz = (float)((double)stats->eff_rate_hz / med);
            }
        }
        if (stats->freq_hz == 0.0f && edges >= 2 && last_edge > first_edge) {
            /* degenerate (too few stored edges / very glitchy window):
             * classic span estimate as the fallback */
            stats->freq_hz = (float)((double)(edges - 1) *
                                     (double)stats->eff_rate_hz /
                                     (last_edge - first_edge));
        }
        stats->edge_count = edges;
    }
    s_last_stats = *stats;
    return 0;
}

/* ---------------- attach / detach ---------------- */

static void find_bulk_in(usb_device_handle_t dev)
{
    const usb_config_desc_t *cfg = NULL;
    s_ctx.bulk_ep = 0;
    s_bulk_ep_count = 0;
    if (usb_host_get_active_config_descriptor(dev, &cfg) != ESP_OK) return;
    /* Parse interface 0 ONCE. Do NOT wrap this in a while loop: the
     * original "scan all interfaces" variant spun forever inside the
     * usb_parse_interface_descriptor walk (2026-12-06: three boots
     * with the worker silently dead inside this function, scope stuck
     * at no_device with the endpoint list line never printed). */
    int offset = 0;
    const usb_intf_desc_t *ifc = usb_parse_interface_descriptor(cfg, 0, 0, &offset);
    if (!ifc) return;
    int ep_off = 0, idx = 0;
    const usb_ep_desc_t *ep;
    size_t seen = 0;
    while ((ep = usb_parse_endpoint_descriptor_by_index(
                ifc, idx++, cfg->wTotalLength, &ep_off)) != NULL) {
        if ((ep->bmAttributes & 0x03) == USB_BM_ATTRIBUTES_XFER_BULK &&
            (ep->bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK)) {
            if (seen < sizeof(s_bulk_eps)) s_bulk_eps[seen++] = ep->bEndpointAddress;
            /* The 6022BE firmware exposes two bulk IN endpoints and
             * serves STALE FIFO content at max host speed on the
             * first one (EP2) - the libusb reference hosts read EP6
             * (0x86) and get the crystal-locked 199,585 B/s stream
             * with no duplicates. Prefer 0x86 when present. */
            if (ep->bEndpointAddress == 0x86 || s_ctx.bulk_ep == 0) {
                s_ctx.bulk_ep = ep->bEndpointAddress;
            }
        }
    }
    s_bulk_ep_count = seen;
    if (seen) {
        ESP_LOGI(TAG, "bulk IN endpoints: %d (using 0x%02x)", (int)seen,
                 s_ctx.bulk_ep);
        for (size_t i = 0; i < seen; i++) {
            ESP_LOGI(TAG, "  ep[%d] = 0x%02x", (int)i, s_bulk_eps[i]);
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
        /* A bare Cypress on the bus means the previous Hantek device
         * (RAM firmware) is definitionally gone: its handle may still be
         * open from before the fw loss and would silently block every
         * future 04b5:6022 probe (the `if (s_ctx.dev)` guard). Release
         * it here unconditionally. Caught live 2026-12-06: stuck
         * no_device + stale s_ctx.dev forever after one device cycle. */
        if (s_ctx.dev) {
            usb_host_interface_release(s_ctx.client, s_ctx.dev, 0);
            usb_host_device_close(s_ctx.client, s_ctx.dev);
            s_ctx.dev = NULL;
            ESP_LOGW(TAG, "cypress appeared: released stale hantek handle");
        }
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
            /* Stale-handle deadlock guard: state says no device yet the
             * handle is alive - a previous cycle leaked it. Self-heal
             * instead of silently dropping every re-probe. */
            if (s_ctx.state != HANTEK_STATE_READY) {
                usb_host_interface_release(s_ctx.client, s_ctx.dev, 0);
                usb_host_device_close(s_ctx.client, s_ctx.dev);
                s_ctx.dev = NULL;
                ESP_LOGW(TAG, "dropped stale hantek handle (state=%d)",
                         (int)s_ctx.state);
            } else {
                usb_host_device_close(s_ctx.client, dev);
                return;
            }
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
    s_ctx.rd_chunk = 16384;   // auto-tuned per rate in hantek_cfg_table
    s_ctx.cap_buf = (uint8_t *)heap_caps_malloc(CAPTURE_MAX, MALLOC_CAP_SPIRAM);
    s_read_ts = (int64_t *)heap_caps_malloc(READ_TS_MAX * sizeof(int64_t),
                                            MALLOC_CAP_SPIRAM);
    s_read_cum = (size_t *)heap_caps_malloc(READ_TS_MAX * sizeof(size_t),
                                            MALLOC_CAP_SPIRAM);
    s_ctx.samplerate = k_rates[s_ctx.sample_idx].rate;
    cal_load();
    for (int i = 0; i < HANTEK_RATE_COUNT; i++) {
        if (!s_rate_cal[i]) s_rate_cal[i] = k_true_rates[i];
    }
    s_ctx.mv_per_digit = hantek_mv_per_digit();
    ESP_LOGI(TAG, "capture buffer: %s, cal mV/digit=%.2f",
             s_ctx.cap_buf ? "512K PSRAM ok" : "ALLOC FAILED",
             s_ctx.mv_per_digit);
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
