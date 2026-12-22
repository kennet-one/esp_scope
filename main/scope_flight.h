// SPDX-License-Identifier: MIT
// Flight recorder transport: continuous min/max-decimated capture of the
// probed line, streamed over a TCP socket on the KMIP tunnel (10.0.0.2).
// The Pi-side ring recorder persists the stream; this firmware only keeps
// a small PSRAM ring so captures never stall on a slow/stalled client.
//
// Wire protocol (v1, "KMFL1"):
//   on accept, one ASCII hello line:
//     "KMFL1 rate=<S/s> gain=<idx> mvd=<mV/digit> ch=<1|2> pts=<n> cap_ms=<ms>\n"
//   then a stream of binary records:
//     [8B ts_ms LE] [2B np LE] [np*2 bytes: min0 max0 min1 max1 ...]
//   ts_ms = scope uptime at capture START (esp_timer). The next record's
//   ts reveals the inter-capture gap (decimate + FX2 restart).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// app_main hook: NVS autostart ("km_link"/"flight" u16 port, 0 = off).
void scope_flight_init(void);

// True while the flight recorder runs (gates scope.cap/cfg/dup).
bool scope_flight_active(void);

// Start streaming on `port` (persist autostart in NVS) / stop (0 = clear).
// Returns ESP_OK or an error; safe to call from the command path.
esp_err_t scope_flight_start(uint16_t port, bool persist);
esp_err_t scope_flight_stop(bool persist);

// One-line status for the scope.flight command.
void scope_flight_status(char *out, size_t out_len);

#ifdef __cplusplus
}
#endif
