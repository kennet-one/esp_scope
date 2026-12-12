// SPDX-License-Identifier: MIT
// Hantek 6022BE USB oscilloscope node - FX2LP (CY7C68013A) host driver.
// Protocol reference: OpenHantek/OpenHantek6022 (GPL-2.0-or-later), local copy
// in mtk-job/scope/ref/. Device: VID 04b4:6022 (no firmware) -> 04b5:6022 (after
// RAM firmware upload via vendor request 0xA0). Sampling data: bulk IN EP.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "usb/usb_host.h"

typedef enum {
    HANTEK_STATE_NO_DEVICE = 0,
    HANTEK_STATE_BOOTLOADING,   // uploading FX2LP firmware
    HANTEK_STATE_READY,         // firmware running, configured
} hantek_state_t;

typedef struct {
    uint32_t samples;       // captured samples (per channel)
    uint8_t  min_raw, max_raw;
    float    mean_raw;
    float    vpp_mv;        // calibrated mV/digit applied
    float    freq_hz;       // interpolated hysteresis cycle count
    float    mean_mv;
    uint64_t duration_us;
    uint32_t eff_rate_hz;   // actual measured stream rate (samples/time)
    uint32_t edge_count;    // rising edges counted for freq
} hantek_stats_t;

// One-shot init (call once from app_main before the hantek task starts).
void hantek_init(void);

// Current state for the console.
hantek_state_t hantek_state(void);
bool hantek_device_present(void);
uint32_t hantek_vid_pid(void);    // e.g. 0x04b56022

// Configuration (indices into the OpenHantek fixedSampleRates table).
// sample_idx: 0..19 (100 S/s .. 48 MS/s), gain_idx: 0..7 (20mV .. 5V per div),
// channels: 1 or 2.
int hantek_cfg_table(uint8_t sample_idx, uint8_t gain_idx, uint8_t channels);
int hantek_cal_output(uint8_t code);   // 0xE6: 0=100Hz, 1..100=N kHz, 103=32Hz, 104..200=(n-100)*10Hz, 201..255=(n-100)*100Hz
uint32_t hantek_current_samplerate(void);
uint8_t hantek_gain_idx(void);
uint8_t hantek_channels(void);
uint8_t hantek_read_channel(void);   // which channel the stats inspect (1|2)
size_t hantek_rd_chunk(void);         // bulk IN read size per transfer
int hantek_set_rd_chunk(size_t bytes); // 512..16384, multiple of 512
uint8_t hantek_bulk_ep(void);         // bulk IN endpoint in use (e.g. 0x86)
int hantek_set_bulk_ep(uint8_t addr); // switch among descriptor-exposed endpoints
int hantek_set_read_channel(uint8_t ch);
float hantek_mv_per_digit(void);     // calibrated scale for the current gain
int hantek_vcal(float reference_mvpp, float *digits_out); // calibrate current gain vs known Vpp
int hantek_rate_cal(float true_hz, uint32_t *lsq_out); // pin true S/s vs crystal cal freq
int hantek_rate_cal_clear(void); // drop the stored rate, fall back to LSQ
int hantek_rate_set(uint32_t sps); // set/clear the stored true rate directly (0 = clear)
int hantek_test_output(uint32_t hz); // crystal test square on GPIO 4 (0 = off)

// Capture `ms` milliseconds into the PSRAM capture buffer, then compute stats.
// Returns 0 on success with `stats` and up to `out_len` raw samples copied to
// `out` (may be NULL to skip the copy; buffer holds the last capture anyway).
int hantek_capture(uint32_t ms, hantek_stats_t *stats, uint8_t *out, size_t out_len);
/* Stats of the LAST capture (zeroed until the first one). */
const hantek_stats_t *hantek_last_stats(void);
/* Duplicate-diagnostic over the last capture: counts byte-identical
 * adjacent 512B blocks (and at small distances) - the FX2 stale
 * re-serve signature. Returns the analyzed length. */
size_t hantek_dup_scan(uint32_t *adj, uint32_t *d2, uint32_t *d3, uint32_t *blocks);

// The capture buffer lives in PSRAM and holds the LAST capture (raw samples,
// channel-interleaved when channels==2).
const uint8_t *hantek_last_capture(void);
size_t hantek_last_capture_len(void);

// Driver task (never returns). Call after usb_host_install().
void hantek_task(void *arg);
void hantek_worker_task(void *arg);
