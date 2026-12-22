// SPDX-License-Identifier: MIT
// Flight recorder transport - see scope_flight.h for the wire protocol.
//
// Task layout (started by scope_flight_start, both die on stop):
//   flight_capture_task: hantek_capture(FLIGHT_CAP_MS) -> decimate into
//     the ring (own buffer, same math as wf_build) -> push. The ONLY
//     capture owner while running - scope.cap/cfg/dup are gated off in
//     scope_proto.c (the hantek handshake is single-slot).
//   flight_server_task: TCP listener on INADDR_ANY:<port> (non-blocking
//     accept so stop works), one client at a time, SO_SNDTIMEO guards a
//     stalled peer; drops the oldest records when the client can't keep
//     up (the Pi ring is the persistence owner, not this chip).

#include "scope_flight.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>

#include "lwip/sockets.h"
#include "lwip/inet.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "hantek_fx2.h"

static const char *TAG = "scope_flight";

#define FLIGHT_POINTS 1024      // min/max pairs per record (2 KB payload)
#define FLIGHT_CAP_MS 1000      // wall time covered by one record
#define FLIGHT_RECS 64          // PSRAM ring slots (~128 KB)

typedef struct {
	uint64_t ts_ms;    // uptime at capture start
	uint16_t np;       // points in data[]
	uint8_t data[FLIGHT_POINTS * 2];
} flight_rec_t;

static volatile bool s_flight_on = false;
static volatile uint16_t s_port = 0;
static volatile bool s_cap_task_up = false;
static volatile bool s_srv_task_up = false;

static flight_rec_t *s_ring = NULL;   // PSRAM, allocated once, never freed
static volatile uint32_t s_head = 0;  // producer writes here
static volatile uint32_t s_tail = 0;  // consumer reads here
static SemaphoreHandle_t s_ring_mu = NULL;

static volatile uint32_t s_recs = 0;     // produced
static volatile uint32_t s_sent = 0;     // streamed to a client
static volatile uint32_t s_dropped = 0;  // overwritten before send
static volatile uint32_t s_clients = 0; // accepted connections
static volatile int64_t s_cap_beat = 0; // capture loop heartbeat (us)

/* ---------------- NVS autostart ---------------- */

static uint16_t flight_nvs_get(void)
{
	uint16_t port = 0;
	nvs_handle_t h;
	if (nvs_open("km_link", NVS_READONLY, &h) == ESP_OK) {
		(void)nvs_get_u16(h, "flight", &port);
		nvs_close(h);
	}
	return port;
}

static esp_err_t flight_nvs_set(uint16_t port)
{
	nvs_handle_t h;
	esp_err_t err = nvs_open("km_link", NVS_READWRITE, &h);
	if (err != ESP_OK)
		return err;
	err = nvs_set_u16(h, "flight", port);
	if (err == ESP_OK)
		err = nvs_commit(h);
	nvs_close(h);
	return err;
}

/* ---------------- ring ---------------- */

static bool ring_alloc(void)
{
	if (s_ring)
		return true;
	s_ring = heap_caps_malloc(sizeof(flight_rec_t) * FLIGHT_RECS,
				  MALLOC_CAP_SPIRAM);
	if (!s_ring) {
		ESP_LOGE(TAG, "ring alloc failed (%u bytes)",
			 (unsigned)(sizeof(flight_rec_t) * FLIGHT_RECS));
		return false;
	}
	memset(s_ring, 0, sizeof(flight_rec_t) * FLIGHT_RECS);
	s_head = s_tail = 0;
	return true;
}

static uint32_t ring_count(void)
{
	return s_head - s_tail; /* both grow monotonically */
}

/* producer: fill slot at head, advance; drop the oldest when full */
static void ring_push(uint64_t ts_ms, uint16_t np, const uint8_t *data)
{
	xSemaphoreTake(s_ring_mu, portMAX_DELAY);
	flight_rec_t *r = &s_ring[s_head % FLIGHT_RECS];
	r->ts_ms = ts_ms;
	r->np = np;
	memcpy(r->data, data, (size_t)np * 2);
	if (s_head - s_tail >= FLIGHT_RECS) {
		s_tail++; /* full: drop the oldest */
		s_dropped++;
	}
	s_head++;
	s_recs++;
	xSemaphoreGive(s_ring_mu);
}

/* consumer: returns NULL when empty */
static bool ring_pop(flight_rec_t *out)
{
	xSemaphoreTake(s_ring_mu, portMAX_DELAY);
	bool got = false;
	if (s_head != s_tail) {
		flight_rec_t *r = &s_ring[s_tail % FLIGHT_RECS];
		memcpy(out, r, sizeof(flight_rec_t));
		s_tail++;
		got = true;
	}
	xSemaphoreGive(s_ring_mu);
	return got;
}

/* ---------------- decimation (same math as wf_build) ---------------- */

static void flight_decimate(const uint8_t *buf, size_t cap, uint16_t points,
			    uint8_t *out)
{
	size_t stride = hantek_channels() > 1 ? 2 : 1;
	size_t off = (hantek_read_channel() == 2 && stride >= 2) ? 1 : 0;
	size_t usable = (cap / stride) * stride;
	for (size_t p = 0; p < points; p++) {
		size_t a = (p * usable) / (points * stride) * stride + off;
		size_t b = ((p + 1) * usable) / (points * stride) * stride + off;
		if (b <= a)
			b = a + stride;
		if (b > usable)
			b = usable - (usable % stride) + off;
		uint8_t mn = 255, mx = 0;
		for (size_t i = a; i < b; i += stride) {
			uint8_t v = buf[i];
			if (v < mn)
				mn = v;
			if (v > mx)
				mx = v;
		}
		if (mn > mx) {
			mn = 0;
			mx = 0;
		}
		out[p * 2] = mn;
		out[p * 2 + 1] = mx;
	}
}

/* ---------------- capture task ---------------- */

static void flight_capture_task(void *argp)
{
	(void)argp;
	s_cap_task_up = true;
	hantek_state_t last_state = HANTEK_STATE_NO_DEVICE;
	ESP_LOGI(TAG, "capture task up (pts=%u cap_ms=%u)",
		 FLIGHT_POINTS, FLIGHT_CAP_MS);
	while (s_flight_on) {
		s_cap_beat = esp_timer_get_time();
		hantek_state_t st = hantek_state();
		if (st != HANTEK_STATE_READY) {
			if (st != last_state)
				ESP_LOGW(TAG, "hantek not ready (state=%d), "
					 "waiting", (int)st);
			last_state = st;
			vTaskDelay(pdMS_TO_TICKS(1000));
			continue;
		}
		last_state = st;
		uint64_t ts_ms = (uint64_t)(esp_timer_get_time() / 1000);
		hantek_stats_t stats;
		int rc = hantek_capture(FLIGHT_CAP_MS, &stats, NULL, 0);
		if (rc != 0) {
			vTaskDelay(pdMS_TO_TICKS(500));
			continue;
		}
		const uint8_t *buf = hantek_last_capture();
		size_t len = hantek_last_capture_len();
		if (!buf || len < 2) {
			vTaskDelay(pdMS_TO_TICKS(500));
			continue;
		}
		static uint8_t dec[FLIGHT_POINTS * 2];
		flight_decimate(buf, len, FLIGHT_POINTS, dec);
		ring_push(ts_ms, FLIGHT_POINTS, dec);
	}
	s_cap_task_up = false;
	ESP_LOGI(TAG, "capture task down (recs=%u dropped=%u)",
		 (unsigned)s_recs, (unsigned)s_dropped);
	vTaskDelete(NULL);
}

/* ---------------- TCP server task ---------------- */

static int send_all(int fd, const uint8_t *buf, size_t len)
{
	size_t off = 0;
	while (off < len) {
		int w = send(fd, buf + off, len - off, 0);
		if (w <= 0)
			return -1;
		off += (size_t)w;
	}
	return 0;
}

static int send_record(int fd, const flight_rec_t *r)
{
	uint8_t hdr[10];
	for (int i = 0; i < 8; i++)
		hdr[i] = (uint8_t)(r->ts_ms >> (8 * i));
	hdr[8] = (uint8_t)(r->np & 0xFF);
	hdr[9] = (uint8_t)(r->np >> 8);
	if (send_all(fd, hdr, sizeof(hdr)) != 0)
		return -1;
	return send_all(fd, r->data, (size_t)r->np * 2);
}

static void flight_server_task(void *argp)
{
	(void)argp;
	s_srv_task_up = true;
	uint16_t port = s_port;
	flight_rec_t *rec = malloc(sizeof(flight_rec_t));
	if (!rec) {
		/* fatal for the server, capture keeps the ring warm */
		ESP_LOGE(TAG, "FLIGHT rec alloc failed");
		s_srv_task_up = false;
		vTaskDelete(NULL);
		return;
	}
	int lfd = -1;
	/* The network stack may not exist yet when this runs from the
	 * app_main autostart (application_init precedes esp_netif/lwIP),
	 * and the km netif comes and goes with the mesh session - so
	 * socket/bind/listen is a RETRY loop, not a one-shot. A failure
	 * here must never kill the flight recorder (wedge-reboot of the
	 * 2026-12-22 night: autostart at boot -> socket failed -> the
	 * whole flight turned itself off). */
	while (s_flight_on && lfd < 0) {
		lfd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
		if (lfd < 0) {
			ESP_LOGW(TAG, "FLIGHT socket err=%d, retry in 5s",
				 (int)errno);
			vTaskDelay(pdMS_TO_TICKS(5000));
			continue;
		}
		struct sockaddr_in sa;
		memset(&sa, 0, sizeof(sa));
		sa.sin_family = AF_INET;
		sa.sin_addr.s_addr = htonl(INADDR_ANY);
		sa.sin_port = htons(port);
		if (bind(lfd, (struct sockaddr *)&sa, sizeof(sa)) != 0 ||
		    listen(lfd, 1) != 0) {
			ESP_LOGW(TAG,
				 "FLIGHT bind/listen port=%u errno=%d "
				 "(netif up?), retry in 5s",
				 (unsigned)port, (int)errno);
			close(lfd);
			lfd = -1;
			vTaskDelay(pdMS_TO_TICKS(5000));
		}
	}
	if (lfd < 0) { /* flight went off while retrying */
		free(rec);
		s_srv_task_up = false;
		vTaskDelete(NULL);
		return;
	}
	fcntl(lfd, F_SETFL, O_NONBLOCK); /* poll loop so flight-off works */
	ESP_LOGI(TAG, "FLIGHT listening on %u", (unsigned)port);

	while (s_flight_on) {
		/* stall guard: the capture task beats s_cap_beat every loop
		 * (~1.05s per cycle, 1s when waiting for the FX2). A frozen
		 * beat with hantek READY = the USB stack wedged inside
		 * hantek_capture (the documented "freeze under capture";
		 * on 2026-12-22 it surfaced as a task-WDT panic, rr=4,
		 * every ~1-7 min of continuous flight captures). Better a
		 * CONTROLLED restart (rr=3, autostart resumes the stream)
		 * than a dirty WDT panic. */
		if (hantek_state() == HANTEK_STATE_READY && s_cap_beat != 0 &&
		    esp_timer_get_time() - s_cap_beat > 15000000) {
			ESP_LOGE(TAG,
				 "STALL: capture beat frozen %lld ms - "
				 "USB wedge, controlled restart",
				 (long long)((esp_timer_get_time() -
					      s_cap_beat) / 1000));
			vTaskDelay(pdMS_TO_TICKS(3000)); /* let logs out */
			esp_restart();
		}
		struct sockaddr_in ca;
		socklen_t cl = sizeof(ca);
		int fd = accept(lfd, (struct sockaddr *)&ca, &cl);
		if (fd < 0) {
			vTaskDelay(pdMS_TO_TICKS(100));
			continue;
		}
		/* a stall must never wedge the server: bounded sends */
		struct timeval tv = { .tv_sec = 5, .tv_usec = 0 };
		setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
		fcntl(fd, F_SETFL, 0);
		s_clients++;
		ESP_LOGI(TAG, "FLIGHT conn from %s (client #%u)",
			 inet_ntoa(ca.sin_addr), (unsigned)s_clients);

		char hello[160];
		snprintf(hello, sizeof(hello),
			 "KMFL1 rate=%lu gain=%u mvd=%.2f ch=%u pts=%u "
			 "cap_ms=%u\n",
			 (unsigned long)hantek_current_samplerate(),
			 (unsigned)hantek_gain_idx(),
			 (double)hantek_mv_per_digit(),
			 (unsigned)hantek_channels(), FLIGHT_POINTS,
			 FLIGHT_CAP_MS);
		if (send_all(fd, (const uint8_t *)hello, strlen(hello)) != 0) {
			close(fd);
			continue;
		}

		uint32_t sent_this = 0;
		while (s_flight_on) {
			if (!ring_pop(rec)) {
				/* stall guard also runs while a client drains
				 * (see the accept loop for the rationale) */
				if (hantek_state() == HANTEK_STATE_READY &&
				    s_cap_beat != 0 &&
				    esp_timer_get_time() - s_cap_beat >
					15000000) {
					ESP_LOGE(TAG,
						 "STALL(c): beat frozen %lld ms"
						 " - controlled restart",
						 (long long)((esp_timer_get_time() -
							      s_cap_beat) / 1000));
					close(fd);
					vTaskDelay(pdMS_TO_TICKS(3000));
					esp_restart();
				}
				vTaskDelay(pdMS_TO_TICKS(50));
				continue;
			}
			if (send_record(fd, rec) != 0)
				break;
			s_sent++;
			sent_this++;
		}
		close(fd);
		ESP_LOGI(TAG, "FLIGHT conn closed sent=%u (total=%u)",
			 (unsigned)sent_this, (unsigned)s_sent);
	}
	free(rec);
	close(lfd);
	s_srv_task_up = false;
	ESP_LOGI(TAG, "FLIGHT off (sent=%u dropped=%u)",
		 (unsigned)s_sent, (unsigned)s_dropped);
	vTaskDelete(NULL);
}

/* ---------------- public API ---------------- */

bool scope_flight_active(void)
{
	return s_flight_on;
}

esp_err_t scope_flight_start(uint16_t port, bool persist)
{
	if (port == 0)
		return ESP_ERR_INVALID_ARG;
	if (s_flight_on)
		return ESP_ERR_INVALID_STATE; /* stop first (see usage reply) */
	if (s_cap_task_up || s_srv_task_up) {
		/* previous stop still winding down - caller may retry */
		return ESP_ERR_INVALID_STATE;
	}
	if (!s_ring_mu) {
		s_ring_mu = xSemaphoreCreateMutex();
		if (!s_ring_mu)
			return ESP_ERR_NO_MEM;
	}
	if (!ring_alloc())
		return ESP_ERR_NO_MEM;
	s_head = s_tail = 0;
	s_recs = s_sent = s_dropped = 0;
	s_port = port;
	s_flight_on = true;
	/* hantek_capture's call chain ran from the 6144-byte V2 mesh task
	 * before; a 4096-byte stack is a stack-overflow panic risk under
	 * the full FX2 transfer path (2026-12-22 chase: flight session died
	 * with SW_CPU_RST ~6 min in). 8192 mirrors hantek_worker_task. */
	if (xTaskCreate(flight_capture_task, "flight_cap", 8192, NULL, 5,
			NULL) != pdPASS) {
		s_flight_on = false;
		return ESP_ERR_NO_MEM;
	}
	if (xTaskCreate(flight_server_task, "flight_srv", 4096, NULL, 5,
			NULL) != pdPASS) {
		s_flight_on = false; /* capture task winds down on its own */
		return ESP_ERR_NO_MEM;
	}
	esp_err_t ne = ESP_OK;
	if (persist)
		ne = flight_nvs_set(port);
	ESP_LOGI(TAG, "flight ON port=%u persist=%d", (unsigned)port,
		 persist ? 1 : 0);
	return ne; /* nvs error is non-fatal: reply flags it */
}

esp_err_t scope_flight_stop(bool persist)
{
	if (!s_flight_on)
		return ESP_ERR_INVALID_STATE;
	s_flight_on = false; /* both tasks poll this and exit */
	esp_err_t ne = ESP_OK;
	if (persist)
		ne = flight_nvs_set(0);
	ESP_LOGI(TAG, "flight OFF persist=%d", persist ? 1 : 0);
	return ne;
}

void scope_flight_status(char *out, size_t out_len)
{
	if (!out || out_len == 0)
		return;
	if (!s_flight_on) {
		snprintf(out, out_len, "flight off (autostart_port=%u)",
			 (unsigned)flight_nvs_get());
		return;
	}
	snprintf(out, out_len,
		 "flight on port=%u ring=%u/%u recs=%u sent=%u "
		 "dropped=%u clients=%u",
		 (unsigned)s_port, (unsigned)ring_count(),
		 (unsigned)FLIGHT_RECS, (unsigned)s_recs,
		 (unsigned)s_sent, (unsigned)s_dropped,
		 (unsigned)s_clients);
}

void scope_flight_init(void)
{
	ESP_LOGI(TAG, "B3: flight transport build 3 "
		 "(stack8192, server-retry, stall-guard 15s)");
	uint16_t port = flight_nvs_get();
	if (port == 0) {
		ESP_LOGI(TAG, "autostart off");
		return;
	}
	/* hantek boots in the background; the capture task waits for READY */
	esp_err_t rc = scope_flight_start(port, false);
	ESP_LOGI(TAG, "autostart port=%u rc=%s", (unsigned)port,
		 rc == ESP_OK ? "ok" : esp_err_to_name(rc));
}
