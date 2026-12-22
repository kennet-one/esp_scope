// SPDX-License-Identifier: MIT
#include "scope_proto.h"
#include "bulk_tx.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_system.h"

#include "hantek_fx2.h"
#include "km_mesh_netif.h"
#include "scope_flight.h"

static const char *TAG = "scope_proto";

#define CAP_MS_MAX 10000
#define WF_POINTS_MAX 1024          // min/max pairs, 2 bytes per point
#define KM_BULK_RAW_MAX (248 * 1024) // clamp: root ring is 256K, drops overflow
/* Line budget of the V2 tunnel log line (150) as actually consumed:
 * "[date time] " (22, prepended by capture_log_line) + "I (uptime) "
 * (11-12) + "scope_proto: " (13) + "WFCHUNK wfi=NN|" (14) = ~61 chars,
 * leaving 88 for base64 -> 66 bytes per chunk (b64 of 66B = 88 chars,
 * multiple of 4). 82B/110 chars overflowed by exactly the timestamp
 * prefix (2026-12-06 chase: chunks arrived cut to 89 chars). */
#define WF_CHUNK_BYTES 66

/* ---------------- waveform view (scope.wf sub-protocol) ----------------
 * scope.wf <points>   build a min/max-decimated view of the last capture,
 *                     reply with geometry + CRC32
 * scope.wf <p> <i>    fetch base64 chunk i (idempotent via the V2 command
 *                     dedupe cache, so retries are free)
 * View bytes: [min0 max0 min1 max1 ...] over channel 1.
 */

static uint8_t s_view[WF_POINTS_MAX * 2];
static size_t s_view_len;
static size_t s_view_points;
static uint32_t s_view_crc;
static uint32_t s_view_rate_hz;

static uint32_t crc32_ieee(const uint8_t *data, size_t len)
{
	uint32_t c = 0xFFFFFFFFu;
	for (size_t i = 0; i < len; i++) {
		c ^= data[i];
		for (int k = 0; k < 8; k++)
			c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
	}
	return ~c;
}

static size_t b64_encode(const uint8_t *src, size_t n, char *dst)
{
	static const char tab[] =
		"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	size_t o = 0;
	size_t i = 0;
	for (; i + 3 <= n; i += 3) {
		uint32_t v = ((uint32_t)src[i] << 16) |
			     ((uint32_t)src[i + 1] << 8) | src[i + 2];
		dst[o++] = tab[(v >> 18) & 63];
		dst[o++] = tab[(v >> 12) & 63];
		dst[o++] = tab[(v >> 6) & 63];
		dst[o++] = tab[v & 63];
	}
	size_t rem = n - i;
	if (rem == 1) {
		uint32_t v = (uint32_t)src[i] << 16;
		dst[o++] = tab[(v >> 18) & 63];
		dst[o++] = tab[(v >> 12) & 63];
		dst[o++] = '=';
		dst[o++] = '=';
	} else if (rem == 2) {
		uint32_t v = ((uint32_t)src[i] << 16) | ((uint32_t)src[i + 1] << 8);
		dst[o++] = tab[(v >> 18) & 63];
		dst[o++] = tab[(v >> 12) & 63];
		dst[o++] = tab[(v >> 6) & 63];
		dst[o++] = '=';
	}
	return o;
}

static int wf_build(size_t points)
{
	const uint8_t *buf = hantek_last_capture();
	size_t cap = hantek_last_capture_len();
	if (!buf || cap < 2 || points == 0 || points > WF_POINTS_MAX) return -1;
	size_t stride = hantek_channels() > 1 ? 2 : 1;
	size_t off = (hantek_read_channel() == 2 && stride >= 2) ? 1 : 0;
	size_t usable = (cap / stride) * stride;
	for (size_t p = 0; p < points; p++) {
		size_t a = (p * usable) / (points * stride) * stride + off;
		size_t b = ((p + 1) * usable) / (points * stride) * stride + off;
		if (b <= a) b = a + stride;
		if (b > usable) b = usable - (usable % stride) + off;
		uint8_t mn = 255, mx = 0;
		for (size_t i = a; i < b; i += stride) {
			uint8_t v = buf[i];
			if (v < mn) mn = v;
			if (v > mx) mx = v;
		}
		if (mn > mx) { mn = 0; mx = 0; }
		s_view[p * 2] = mn;
		s_view[p * 2 + 1] = mx;
	}
	s_view_points = points;
	s_view_len = points * 2;
	s_view_crc = crc32_ieee(s_view, s_view_len);
	return 0;
}

static const char *state_name(void)
{
	switch (hantek_state()) {
	case HANTEK_STATE_NO_DEVICE:
		return "no_device";
	case HANTEK_STATE_BOOTLOADING:
		return "fw_upload";
	case HANTEK_STATE_READY:
		return "ready";
	}
	return "?";
}

static void fmt_stats(const hantek_stats_t *st, char *out, size_t out_len)
{
	// Frequency and amplitude first: the root's 64-byte command-detail
	// window and log-line truncation would otherwise cut them off.
	snprintf(out, out_len,
		 "f=%.1f v=%.1f m=%+.1f e=%lu r=%lu",
		 st->freq_hz, st->vpp_mv, st->mean_mv,
		 (unsigned long)st->edge_count,
		 (unsigned long)st->eff_rate_hz);
}

static void cmd_status(char *reply, size_t reply_len)
{
	const esp_app_desc_t *app = esp_app_get_description();
	esp_ota_img_states_t ota_state = ESP_OTA_IMG_VALID;
	const esp_partition_t *running = esp_ota_get_running_partition();
	bool ota_known = running &&
			  esp_ota_get_state_partition(running, &ota_state) ==
				  ESP_OK;
	char ip[16] = "none";
	(void)km_netif_sta_ip4(ip, sizeof(ip));
	char gw[16] = "none";
	(void)km_netif_sta_gw4(gw, sizeof(gw));
	snprintf(reply, reply_len,
		 "st=%s rate=%lu ch=%u/%u g=%d mvd=%.2f rd=%u ep=0x%02x ver=%s "
		 "ota=%s ip=%s gw=%s rr=%d netif=%d",
		 state_name(), (unsigned long)hantek_current_samplerate(),
		 (unsigned)hantek_read_channel(), (unsigned)hantek_channels(),
		 (int)hantek_gain_idx(), hantek_mv_per_digit(),
		 (unsigned)hantek_rd_chunk(), (unsigned)hantek_bulk_ep(),
		 app ? app->version : "?",
		 !ota_known ? "?" :
			(ota_state == ESP_OTA_IMG_VALID ? "val" : "pend"),
		 ip, gw, (int)esp_reset_reason(),
		 km_netif_node_enabled() ? 1 : 0);
}

/* scope.ch <1|2>: select which channel the stats/waveform inspect. */
static void cmd_channel(int ch, char *reply, size_t reply_len, esp_err_t *err)
{
	if (hantek_set_read_channel((uint8_t)ch) == 0) {
		snprintf(reply, reply_len, "ok read=ch%d stream_ch=%u rate=%luS/s",
			 ch, (unsigned)hantek_channels(),
			 (unsigned long)hantek_current_samplerate());
	} else {
		*err = ESP_ERR_INVALID_STATE;
		snprintf(reply, reply_len, "ch select failed state=%s",
			 state_name());
	}
}

/* ---------------- TCP test worker (phase 2 E2E) ----------------
 * MUST run in its own task: executing this inline in the V2 command
 * context (mesh rx task) blocked RX for 10s+ per attempt, starved
 * the mesh RX window and ended in a PANIC (reset_reason=4, even with
 * a 1KB blast). The command only validates args and spawns this
 * worker; the result arrives as a TCPTEST log line via the relay. */

typedef struct {
	uint32_t ip4;
	uint16_t port;
	uint32_t total;
} tcp_test_arg_t;

static volatile bool s_tcp_test_busy = false;

static void tcp_test_task(void *argp)
{
	tcp_test_arg_t a = *(tcp_test_arg_t *)argp;
	free(argp);

	struct sockaddr_in sa;
	memset(&sa, 0, sizeof(sa));
	sa.sin_family = AF_INET;
	sa.sin_addr.s_addr = a.ip4;
	sa.sin_port = htons(a.port);

	int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
	bool ok = false;
	size_t sent = 0;
	int64_t dt_ms = 0;
	if (fd >= 0) {
		fcntl(fd, F_SETFL, O_NONBLOCK);
		int rc = connect(fd, (struct sockaddr *)&sa, sizeof(sa));
		if (rc == 0) {
			ok = true;
		} else if (errno == EINPROGRESS) {
			fd_set wset;
			FD_ZERO(&wset);
			FD_SET(fd, &wset);
			struct timeval tv = { .tv_sec = 10, .tv_usec = 0 };
			ok = select(fd + 1, NULL, &wset, NULL, &tv) > 0;
		}
		if (ok) {
			fcntl(fd, F_SETFL, 0);
			/* heap buffer: never a large stack array here */
			uint8_t *buf = malloc(4096);
			if (buf) {
				for (size_t i = 0; i < 4096; i++)
					buf[i] = (uint8_t)((i ^ 0xA5) & 0xFF);
				const int64_t t0 = esp_timer_get_time();
				while (sent < a.total) {
					size_t n = a.total - sent;
					if (n > 4096) n = 4096;
					int w = send(fd, buf, n, 0);
					if (w < 0 && errno != EAGAIN) break;
					if (w > 0) sent += (size_t)w;
				}
				dt_ms = (esp_timer_get_time() - t0) / 1000;
				free(buf);
			}
		}
		close(fd);
	}
	ESP_LOGI(TAG, "TCPTEST %s sent=%u of=%u in=%lldms rate=%luB/s",
		 fd < 0 ? "socket_failed" : (ok ? "ok" : "connect_failed"),
		 (unsigned)sent, (unsigned)a.total, (long long)dt_ms,
		 dt_ms ? (unsigned long)(sent * 1000 / dt_ms) : 0UL);
	s_tcp_test_busy = false;
	vTaskDelete(NULL);
}

/* ---------------- TCP echo server (scope.echo, portmap vehicle) ----
 * The landlord's router blocks client-to-client relaying, so the
 * LAN-facing architecture is: laptop -> root:port (ip_portmap_add)
 * -> 10.0.0.2:<port> (KMIP tunnel) -> this listener. Echo proves the
 * full loop before real stream payloads ride it. */
static volatile bool s_echo_run = false;
static int s_echo_port = 0;

static void echo_server_task(void *argp)
{
	(void)argp;
	int lfd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
	if (lfd < 0) {
		ESP_LOGE(TAG, "ECHO socket_failed");
		s_echo_run = false;
		vTaskDelete(NULL);
		return;
	}
	struct sockaddr_in sa;
	memset(&sa, 0, sizeof(sa));
	sa.sin_family = AF_INET;
	sa.sin_addr.s_addr = htonl(INADDR_ANY);
	sa.sin_port = htons((uint16_t)s_echo_port);
	if (bind(lfd, (struct sockaddr *)&sa, sizeof(sa)) != 0 ||
	    listen(lfd, 1) != 0) {
		ESP_LOGE(TAG, "ECHO bind/listen port=%d errno=%d",
		         s_echo_port, (int)errno);
		close(lfd);
		s_echo_run = false;
		vTaskDelete(NULL);
		return;
	}
	fcntl(lfd, F_SETFL, O_NONBLOCK); /* poll loop so echo-off works */
	ESP_LOGI(TAG, "ECHO listening on %d", s_echo_port);
	uint8_t *buf = malloc(4096);
	if (!buf) {
		close(lfd);
		s_echo_run = false;
		vTaskDelete(NULL);
		return;
	}
	size_t grand = 0;
	while (s_echo_run) {
		struct sockaddr_in ca;
		socklen_t cl = sizeof(ca);
		int fd = accept(lfd, (struct sockaddr *)&ca, &cl);
		if (fd < 0) {
			vTaskDelay(pdMS_TO_TICKS(100));
			continue;
		}
		ESP_LOGI(TAG, "ECHO conn from %s", inet_ntoa(ca.sin_addr));
		fcntl(fd, F_SETFL, 0);
		size_t total = 0;
		for (;;) {
			int n = recv(fd, buf, 4096, 0);
			if (n <= 0)
				break;
			int off = 0;
			int dead = 0;
			while (off < n) {
				int w = send(fd, buf + off, (size_t)(n - off), 0);
				if (w <= 0) { dead = 1; break; }
				off += w;
			}
			if (dead)
				break;
			total += (size_t)n;
		}
		close(fd);
		grand += total;
		ESP_LOGI(TAG, "ECHO conn closed rx=%u (total=%u)",
		         (unsigned)total, (unsigned)grand);
	}
	free(buf);
	close(lfd);
	ESP_LOGI(TAG, "ECHO off (total=%u)", (unsigned)grand);
	vTaskDelete(NULL);
}

/* Accept/pre-check path (result == NULL): match the command WITHOUT
 * side effects and WITHOUT logging. The V2 layer calls this once for
 * "does this node know the command" and then again with a result
 * buffer for the real execution; executing in BOTH calls ran every
 * command twice and — once commands got fast (async tcp) — raced two
 * tasks through the vprintf hook, corrupting tinystdio state and
 * panicking on a BREAK assert (2026-12-13, coredump + live console).
 * Keep this table in sync with the branch chain below. */
static bool scope_command_known(const char *text)
{
	if (strcmp(text, "scope.status") == 0) return true;
	if (strcmp(text, "scope.scan") == 0) return true;
	if (strncmp(text, "scope.cfg ", 10) == 0) return true;
	if (strncmp(text, "scope.cap ", 10) == 0) return true;
	if (strncmp(text, "scope.ch ", 9) == 0) return true;
	if (strncmp(text, "scope.cal ", 10) == 0) return true;
	if (strncmp(text, "scope.vcal ", 10) == 0) return true;
	if (strncmp(text, "scope.test ", 11) == 0) return true;
	if (strncmp(text, "scope.rd ", 9) == 0) return true;
	if (strncmp(text, "scope.dup ", 10) == 0) return true;
	if (strncmp(text, "scope.ep ", 9) == 0) return true;
	if (strncmp(text, "scope.sr ", 9) == 0) return true;
	if (strncmp(text, "scope.rcal ", 11) == 0) return true;
	if (strncmp(text, "scope.wfp ", 10) == 0) return true;
	if (strncmp(text, "scope.flight", 12) == 0) return true;
	if (strncmp(text, "scope.tcp ", 10) == 0) return true;
	if (strncmp(text, "scope.netif ", 12) == 0) return true;
	if (strncmp(text, "scope.ping ", 11) == 0) return true;
	if (strncmp(text, "scope.echo ", 11) == 0) return true;
	if (strncmp(text, "scope.pace ", 11) == 0) return true;
	if (strncmp(text, "scope.wfb ", 10) == 0) return true;
	if (strncmp(text, "scope.raw ", 10) == 0) return true;
	if (strncmp(text, "scope.wf ", 8) == 0) return true;
	return false;
}

/* ---------------- ICMP probe (lwIP raw socket) ----------------
 * Bisect tool: ICMP echo through the same netif/tunnel path — if
 * ping works but TCP connects time out, the failure is TCP-specific;
 * if ping dies too, the rx handoff into lwIP is broken. */

typedef struct {
	uint32_t ip4;
	uint8_t count;
} ping_arg_t;

static volatile bool s_ping_busy = false;

static uint16_t ping_cksum(uint16_t *p, size_t bytes)
{
	uint32_t sum = 0;
	while (bytes > 1) {
		sum += *p++;
		bytes -= 2;
	}
	if (bytes == 1)
		sum += *(uint8_t *)p;
	sum = (sum >> 16) + (sum & 0xFFFF);
	sum += (sum >> 16);
	return (uint16_t)(~sum);
}

static void ping_task(void *argp)
{
	ping_arg_t a = *(ping_arg_t *)argp;
	free(argp);

	int fd = socket(AF_INET, SOCK_RAW, IPPROTO_ICMP);
	if (fd < 0) {
		ESP_LOGE(TAG, "PING socket rc=%d", errno);
		s_ping_busy = false;
		vTaskDelete(NULL);
	}
	struct sockaddr_in dst;
	memset(&dst, 0, sizeof(dst));
	dst.sin_family = AF_INET;
	dst.sin_addr.s_addr = a.ip4;

	uint8_t pkt[64];
	uint32_t ok = 0, sent = 0;
	for (uint32_t seq = 0; seq < a.count; seq++) {
		memset(pkt, 0, sizeof(pkt));
		pkt[0] = 8; /* echo request */
		pkt[1] = 0;
		*(uint16_t *)(pkt + 4) = htons((uint16_t)(seq + 1)); /* id */
		*(uint16_t *)(pkt + 6) = htons((uint16_t)seq);       /* seq */
		*(uint16_t *)(pkt + 2) = ping_cksum((uint16_t *)pkt, sizeof(pkt));
		if (sendto(fd, pkt, sizeof(pkt), 0,
			   (struct sockaddr *)&dst, sizeof(dst)) >= 0)
			sent++;
		/* wait up to 1.5s for a reply */
		uint8_t in[128];
		for (int spin = 0; spin < 15; spin++) {
			fd_set rset;
			FD_ZERO(&rset);
			FD_SET(fd, &rset);
			struct timeval tv = { .tv_sec = 0, .tv_usec = 100000 };
			if (select(fd + 1, &rset, NULL, NULL, &tv) <= 0)
				continue;
			struct sockaddr_in from;
			socklen_t fl = sizeof(from);
			int n = recvfrom(fd, in, sizeof(in), 0,
					 (struct sockaddr *)&from, &fl);
			if (n >= 36 && in[20] == 0) {
				uint16_t rid = (uint16_t)((in[24] << 8) | in[25]);
				uint16_t rseq = (uint16_t)((in[26] << 8) | in[27]);
				if (rid == (uint16_t)(seq + 1) && rseq == (uint16_t)seq) {
					ok++;
					break;
				}
			}
		}
		vTaskDelay(pdMS_TO_TICKS(200));
	}
	close(fd);
	ESP_LOGI(TAG, "PING %u.%u.%u.%u sent=%u ok=%u",
		 (a.ip4 >> 0) & 0xFF, (a.ip4 >> 8) & 0xFF,
		 (a.ip4 >> 16) & 0xFF, (a.ip4 >> 24) & 0xFF,
		 (unsigned)sent, (unsigned)ok);
	s_ping_busy = false;
	vTaskDelete(NULL);
}

bool scope_handle_command(const char *text, esp_err_t *err, char *result,
			  size_t result_size)
{
	if (!text) return false;
	/* no-buffer call = accept/pre-check: match only, never execute
	 * (see scope_command_known above for why) */
	if (!result || result_size == 0)
		return scope_command_known(text);
	ESP_LOGI(TAG, "cmd rx: \"%s\" (result_size=%u)", text,
		 (unsigned)result_size);
	esp_err_t local_err = ESP_OK;
	if (!err) err = &local_err;
	char reply[192] = "";
	bool handled = true;

	if (strcmp(text, "scope.status") == 0) {
		cmd_status(reply, sizeof(reply));
	} else if (strcmp(text, "scope.scan") == 0) {
		cmd_status(reply, sizeof(reply));
	} else if (strncmp(text, "scope.cfg ", 10) == 0) {
		if (scope_flight_active()) {
			/* geometry owner is the flight recorder while it
			 * runs (single-slot hantek handshake) */
			*err = ESP_ERR_INVALID_STATE;
			snprintf(reply, sizeof(reply),
				 "err cfg busy: flight on (scope.flight 0)");
		} else {
		int sample_idx = -1, gain_idx = -1, channels = -1;
		if (sscanf(text + 10, "%d %d %d", &sample_idx, &gain_idx,
			   &channels) == 3) {
			int rc = hantek_cfg_table((uint8_t)sample_idx,
						  (uint8_t)gain_idx,
						  (uint8_t)channels);
			if (rc == 0) {
				snprintf(reply, sizeof(reply), "ok rate=%luS/s",
					 (unsigned long)hantek_current_samplerate());
			} else {
				*err = ESP_ERR_INVALID_STATE;
				snprintf(reply, sizeof(reply),
					 "cfg rc=%d state=%s",
					 rc, state_name());
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply), "usage: scope.cfg <sIdx> <gIdx> <ch>");
		}
		}
	} else if (strncmp(text, "scope.cap ", 10) == 0) {
		if (scope_flight_active()) {
			/* hantek_capture is single-slot; the flight task
			 * owns it while streaming (see scope_flight.c) */
			*err = ESP_ERR_INVALID_STATE;
			snprintf(reply, sizeof(reply),
				 "err cap busy: flight on (scope.flight 0)");
		} else {
		int ms = 0;
		if (sscanf(text + 10, "%d", &ms) == 1 && ms > 0 && ms <= CAP_MS_MAX) {
			hantek_stats_t stats;
			int rc = hantek_capture((uint32_t)ms, &stats, NULL, 0);
			if (rc == 0) {
				s_view_rate_hz = stats.eff_rate_hz;
				fmt_stats(&stats, reply, sizeof(reply));
			} else {
				*err = ESP_ERR_INVALID_STATE;
				snprintf(reply, sizeof(reply), "capture rc=%d state=%s",
					 rc, state_name());
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply), "usage: scope.cap <ms 1..%d>",
				 CAP_MS_MAX);
		}
		}
	} else if (strncmp(text, "scope.ch ", 9) == 0) {
		int ch = 0;
		if (sscanf(text + 9, "%d", &ch) == 1 && (ch == 1 || ch == 2)) {
			cmd_channel(ch, reply, sizeof(reply), err);
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply), "usage: scope.ch <1|2>");
		}
	} else if (strncmp(text, "scope.cal ", 10) == 0) {
		int code = -1;
		if (sscanf(text + 10, "%d", &code) == 1 && code >= 0 && code <= 255) {
			int rc = hantek_cal_output((uint8_t)code);
			if (rc == 0) {
				snprintf(reply, sizeof(reply), "ok cal code=%d", code);
			} else {
				*err = ESP_ERR_INVALID_STATE;
				snprintf(reply, sizeof(reply), "cal rc=%d state=%s",
					 rc, state_name());
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply),
				 "usage: scope.cal <0..255> (0=100Hz,1-100=kHz)");
		}
	} else if (strncmp(text, "scope.vcal ", 10) == 0) {
		int mv = 0;
		if (sscanf(text + 10, "%d", &mv) == 1 && mv > 0 && mv <= 10000) {
			float vdig = 0.0f;
			int rc = hantek_vcal((float)mv, &vdig);
			if (rc == 0) {
				snprintf(reply, sizeof(reply),
					 "ok gain=%d mV/digit=%.2f dig=%.1f",
					 (int)hantek_gain_idx(),
					 hantek_mv_per_digit(), vdig);
			} else {
				*err = ESP_ERR_INVALID_STATE;
				snprintf(reply, sizeof(reply), "vcal rc=%d state=%s",
					 rc, state_name());
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply),
				 "usage: scope.vcal <real mVpp 1..10000>");
		}
	} else if (strncmp(text, "scope.test ", 11) == 0) {
		int hz = -1;
		if (sscanf(text + 11, "%d", &hz) == 1 && hz >= 0 && hz <= 200000) {
			int rc = hantek_test_output((uint32_t)hz);
			if (rc == 0) {
				snprintf(reply, sizeof(reply), "ok test=%d", hz);
			} else {
				*err = ESP_ERR_INVALID_STATE;
				snprintf(reply, sizeof(reply), "test rc=%d", rc);
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply), "usage: scope.test <Hz 0..200000>");
		}
	} else if (strncmp(text, "scope.rd ", 9) == 0) {
		long bytes = 0;
		if (sscanf(text + 9, "%ld", &bytes) == 1 && bytes >= 0) {
			if (bytes == 0) bytes = 512;   /* reset to the honest default */
			int rc = hantek_set_rd_chunk((size_t)bytes);
			if (rc == 0) {
				snprintf(reply, sizeof(reply), "ok rd=%lu",
					 (unsigned long)hantek_rd_chunk());
			} else {
				*err = ESP_ERR_INVALID_ARG;
				snprintf(reply, sizeof(reply),
					 "usage: scope.rd <512..16384, multiple of 512>");
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply),
				 "usage: scope.rd <512..16384, multiple of 512>");
		}
	} else if (strncmp(text, "scope.dup ", 10) == 0) {
		if (scope_flight_active()) {
			/* dup does its own capture - single-slot owner is
			 * the flight task while it runs */
			*err = ESP_ERR_INVALID_STATE;
			snprintf(reply, sizeof(reply),
				 "err dup busy: flight on (scope.flight 0)");
		} else {
		int ms = 500;
		if (sscanf(text + 10, "%d", &ms) != 1 || ms < 50 || ms > 10000) ms = 500;
		hantek_stats_t st;
		int rc = hantek_capture((uint32_t)ms, &st, NULL, 0);
		if (rc == 0) {
			uint32_t adj, d2, d3, blocks;
			size_t len = hantek_dup_scan(&adj, &d2, &d3, &blocks);
			snprintf(reply, sizeof(reply),
				 "dup bl=%lu adj=%lu d2=%lu d3=%lu len=%lu e=%lu",
				 (unsigned long)blocks, (unsigned long)adj,
				 (unsigned long)d2, (unsigned long)d3,
				 (unsigned long)len,
				 (unsigned long)st.edge_count);
		} else {
			*err = ESP_ERR_INVALID_STATE;
			snprintf(reply, sizeof(reply), "dup rc=%d state=%s", rc,
				 state_name());
		}
		}
	} else if (strncmp(text, "scope.ep ", 9) == 0) {
		unsigned ep = 0;
		if (sscanf(text + 9, "%x", &ep) == 1 && ep > 0 && ep <= 0xFF) {
			int rc = hantek_set_bulk_ep((uint8_t)ep);
			if (rc == 0) {
				snprintf(reply, sizeof(reply), "ok ep=0x%02x",
					 (unsigned)hantek_bulk_ep());
			} else {
				*err = ESP_ERR_INVALID_ARG;
				snprintf(reply, sizeof(reply),
					 "ep 0x%02x not in descriptor", ep);
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply),
				 "usage: scope.ep <hex, e.g. 0x86>");
		}
	} else if (strncmp(text, "scope.sr ", 9) == 0) {
		long sps = -1;
		if (sscanf(text + 9, "%ld", &sps) == 1 && sps >= 0 && sps <= 60000000) {
			int rc = hantek_rate_set((uint32_t)sps);
			if (rc == 0) {
				snprintf(reply, sizeof(reply), "ok sr=%ld", sps);
			} else {
				*err = ESP_ERR_INVALID_STATE;
				snprintf(reply, sizeof(reply), "sr rc=%d", rc);
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply), "usage: scope.sr <S/s 0..60000000>");
		}
	} else if (strncmp(text, "scope.rcal ", 11) == 0) {
		int hz = 0;
		if (sscanf(text + 11, "%d", &hz) == 1 && hz == 0) {
			(void)hantek_rate_cal_clear();
			snprintf(reply, sizeof(reply), "ok cleared");
		} else if (sscanf(text + 11, "%d", &hz) == 1 && hz >= 10 && hz <= 500000) {
			uint32_t lsq = 0;
			int rc = hantek_rate_cal((float)hz, &lsq);
			if (rc == 0) {
				snprintf(reply, sizeof(reply), "ok lsq=%lu stored",
					 (unsigned long)lsq);
			} else {
				*err = ESP_ERR_INVALID_STATE;
				snprintf(reply, sizeof(reply), "rcal rc=%d state=%s",
					 rc, state_name());
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply),
					 "usage: scope.rcal <true cal Hz 10..500000>");
		}
	} else if (strncmp(text, "scope.wfp ", 10) == 0) {
		int points = 0;
		if (sscanf(text + 10, "%d", &points) == 1 && points > 0 &&
		    points <= WF_POINTS_MAX) {
			if (wf_build((size_t)points) == 0) {
				size_t chunks = (s_view_len + WF_CHUNK_BYTES - 1) /
					 WF_CHUNK_BYTES;
				char b64[160];
				for (size_t c = 0; c < chunks; c++) {
					size_t off = c * WF_CHUNK_BYTES;
					size_t n = s_view_len - off;
					if (n > WF_CHUNK_BYTES) n = WF_CHUNK_BYTES;
					size_t o = b64_encode(s_view + off, n, b64);
					b64[o] = '\0';
					ESP_LOGI(TAG, "WFCHUNK wfi=%u|%s", (unsigned)c, b64);
				}
				snprintf(reply, sizeof(reply),
						 "wf p=%u c=%u ck=%08lx r=%lu",
						 (unsigned)s_view_points, (unsigned)chunks,
						 (unsigned long)s_view_crc,
						 (unsigned long)s_view_rate_hz);
			} else {
				*err = ESP_ERR_INVALID_STATE;
				snprintf(reply, sizeof(reply), "no capture (run scope.cap first)");
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply),
					 "usage: scope.wfp <points 1..%d>", WF_POINTS_MAX);
		}
	} else if (strncmp(text, "scope.tcp ", 10) == 0) {
		/* TCP-over-mesh phase 2 E2E: open a real TCP socket and blast a
		 * known pattern to a LAN server (child -> root NAPT -> laptop).
		 * Integrity: byte i = (i ^ 0xA5) & 0xFF; the sink verifies.
		 * ASYNC: spawns tcp_test_task and replies immediately - the
		 * result comes back as a TCPTEST log line (see worker above). */
		char ip[40];
		int port = 0, kb = 0;
		if (sscanf(text + 10, "%39s %d %d", ip, &port, &kb) == 3 &&
		    port > 0 && port < 65536 && kb > 0 && kb <= 4096) {
			uint32_t ip4 = 0;
			if (inet_pton(AF_INET, ip, &ip4) != 1) {
				snprintf(reply, sizeof(reply), "tcp bad ip");
			} else if (s_tcp_test_busy) {
				snprintf(reply, sizeof(reply), "tcp busy");
			} else {
				tcp_test_arg_t *a = malloc(sizeof(*a));
				if (!a) {
					snprintf(reply, sizeof(reply), "tcp no mem");
				} else {
					a->ip4 = ip4;
					a->port = (uint16_t)port;
					a->total = (uint32_t)kb * 1024;
					if (xTaskCreate(tcp_test_task, "tcp_test",
							5120, a, 5,
						NULL) == pdPASS) {
						s_tcp_test_busy = true;
						snprintf(reply, sizeof(reply),
							 "ok tcp started %s:%d %dKB "
							 "(result in TCPTEST log)",
							 ip, port, kb);
					} else {
						free(a);
						snprintf(reply, sizeof(reply),
							 "tcp task spawn failed");
					}
				}
			}
		} else {
			snprintf(reply, sizeof(reply),
				 "usage: scope.tcp <ip> <port> <kb 1..4096>");
		}
	} else if (strncmp(text, "scope.ping ", 11) == 0) {
		/* ICMP echo through the netif tunnel; reply via PING log line */
		char ip[40];
		int count = 4;
		if (sscanf(text + 11, "%39s %d", ip, &count) >= 1 &&
		    count > 0 && count <= 20) {
			uint32_t ip4 = 0;
			if (inet_pton(AF_INET, ip, &ip4) != 1) {
				snprintf(reply, sizeof(reply), "ping bad ip");
			} else if (s_ping_busy) {
				snprintf(reply, sizeof(reply), "ping busy");
			} else {
				ping_arg_t *a = malloc(sizeof(*a));
				if (!a) {
					snprintf(reply, sizeof(reply), "ping no mem");
				} else {
					a->ip4 = ip4;
					a->count = (uint8_t)count;
					if (xTaskCreate(ping_task, "scope_ping",
							4096, a, 5,
							NULL) == pdPASS) {
						s_ping_busy = true;
						snprintf(reply, sizeof(reply),
							 "ok ping %s x%d "
							 "(result in PING log)",
							 ip, count);
					} else {
						free(a);
						snprintf(reply, sizeof(reply),
							 "ping spawn failed");
					}
				}
			}
		} else {
			snprintf(reply, sizeof(reply),
				 "usage: scope.ping <ip> [count 1..20]");
		}
	} else if (strncmp(text, "scope.echo ", 11) == 0) {
		/* TCP echo listener (portmap vehicle, see echo_server_task) */
		int port = 0;
		if (sscanf(text + 11, "%d", &port) == 1 && port >= 0 &&
		    port <= 65535) {
			if (port == 0) {
				s_echo_run = false;
				snprintf(reply, sizeof(reply), "ok echo off");
			} else if (s_echo_run) {
				snprintf(reply, sizeof(reply),
					 "err echo busy on %d", s_echo_port);
			} else {
				s_echo_port = port;
				s_echo_run = true;
				if (xTaskCreate(echo_server_task, "scope_echo",
						4096, NULL, 5, NULL) != pdPASS) {
					s_echo_run = false;
					snprintf(reply, sizeof(reply),
						 "err echo task");
				} else {
					snprintf(reply, sizeof(reply),
						 "ok echo on %d", port);
				}
			}
		} else {
			snprintf(reply, sizeof(reply),
				 "usage: scope.echo <port|0=off>");
		}
	} else if (strncmp(text, "scope.pace ", 11) == 0) {
		/* Tunnel TX pacing A/B knob (see km_netif_set_tx_pacing) */
		int n = -1;
		if (sscanf(text + 11, "%d", &n) == 1 && n >= 0 && n <= 8) {
			km_netif_set_tx_pacing((uint32_t)n);
			snprintf(reply, sizeof(reply), "ok pace every=%d%s",
				 n, n == 0 ? " (off)" : "");
		} else {
			snprintf(reply, sizeof(reply),
				 "usage: scope.pace <0-8>");
		}
	} else if (strncmp(text, "scope.netif ", 12) == 0) {
		/* NVS gate for the phase-2 STA netif (no-rebuild bisect switch):
		 * 0 = skip km_netif_node_start on the next boot/rejoin. */
		int on = -1;
		if (sscanf(text + 12, "%d", &on) == 1 && (on == 0 || on == 1)) {
			esp_err_t ne = km_netif_node_set_enabled(on != 0);
			snprintf(reply, sizeof(reply), "%s netif=%d (applies next boot)",
				 ne == ESP_OK ? "ok" : "nvs_err", on);
		} else {
			snprintf(reply, sizeof(reply),
				 "usage: scope.netif <0|1>");
		}
	} else if (strncmp(text, "scope.flight", 12) == 0) {
		/* Flight recorder: continuous min/max stream over TCP
		 * (KMFL1 protocol, see scope_flight.c). Bare = status,
		 * <port> = on (persisted), 0 = off. */
		if (text[12] == '\0') {
			scope_flight_status(reply, sizeof(reply));
		} else if (text[12] == ' ') {
			int port = -1;
			if (sscanf(text + 13, "%d", &port) == 1 &&
			    port >= 0 && port <= 65535) {
				if (port == 0) {
					if (scope_flight_stop(true) == ESP_OK) {
						snprintf(reply, sizeof(reply),
							 "ok flight off (autostart cleared)");
					} else {
						*err = ESP_ERR_INVALID_STATE;
						snprintf(reply, sizeof(reply),
							 "err flight already off");
					}
				} else if (scope_flight_active()) {
					*err = ESP_ERR_INVALID_STATE;
					snprintf(reply, sizeof(reply),
						 "err flight busy on %u (scope.flight 0 first)",
						 (unsigned)port);
				} else {
					esp_err_t fe = scope_flight_start(
						(uint16_t)port, true);
					if (fe == ESP_OK) {
						snprintf(reply, sizeof(reply),
							 "ok flight on port=%d autostart=1",
							 port);
					} else if (fe == ESP_ERR_INVALID_STATE) {
						*err = ESP_ERR_INVALID_STATE;
						snprintf(reply, sizeof(reply),
							 "err flight stopping, retry in 2s");
					} else {
						*err = fe;
						snprintf(reply, sizeof(reply),
							 "flight start rc=%d (nvs?)",
							 (int)fe);
					}
				}
			} else {
				*err = ESP_ERR_INVALID_ARG;
				snprintf(reply, sizeof(reply),
					 "usage: scope.flight [<port|0=off>]");
			}
		} else {
			handled = false;
		}
	} else if (strncmp(text, "scope.wfb ", 10) == 0) {
		int points = 0;
		if (sscanf(text + 10, "%d", &points) == 1 && points > 0 &&
		    points <= WF_POINTS_MAX) {
			if (wf_build((size_t)points) == 0) {
				size_t pkts = 0;
				int rc = km_bulk_send(KM_BULK_TYPE_WF, s_view,
						      s_view_len, &pkts);
				if (rc == 0) {
					snprintf(reply, sizeof(reply),
						 "ok wfb p=%u bytes=%u pkts=%u ck=%08lx r=%lu",
						 (unsigned)s_view_points,
						 (unsigned)s_view_len,
						 (unsigned)pkts,
						 (unsigned long)s_view_crc,
						 (unsigned long)s_view_rate_hz);
				} else {
					*err = ESP_ERR_INVALID_STATE;
					snprintf(reply, sizeof(reply),
						 "wfb send rc=%d", rc);
				}
			} else {
				*err = ESP_ERR_INVALID_STATE;
				snprintf(reply, sizeof(reply),
					 "no capture (run scope.cap first)");
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply),
				 "usage: scope.wfb <points 1..%d>", WF_POINTS_MAX);
		}
	} else if (strncmp(text, "scope.raw ", 10) == 0) {
		/* Phase 1.5: ship the raw capture buffer over the bulk channel.
		 * Root ring is 256K and drops what doesn't fit, so clamp to
		 * 248K (a hair under) - the sender is the integrity owner. */
		long want = 0;
		if (sscanf(text + 10, "%ld", &want) == 1 && want > 0 &&
		    want <= KM_BULK_RAW_MAX) {
			const uint8_t *cap = hantek_last_capture();
			size_t len = hantek_last_capture_len();
			if (!cap || len < 2) {
				*err = ESP_ERR_INVALID_STATE;
				snprintf(reply, sizeof(reply),
					 "no capture (run scope.cap first)");
			} else {
				size_t n = (size_t)want < len ? (size_t)want : len;
				uint32_t crc = crc32_ieee(cap, n);
				size_t pkts = 0;
				int rc = km_bulk_send(KM_BULK_TYPE_RAW, cap, n, &pkts);
				if (rc == 0) {
					const hantek_stats_t *st = hantek_last_stats();
					snprintf(reply, sizeof(reply),
						 "ok raw bytes=%u of=%u pkts=%u ck=%08lx"
						 " r=%lu ch=%u ms=%u",
						 (unsigned)n, (unsigned)len,
						 (unsigned)pkts,
						 (unsigned long)crc,
						 (unsigned long)st->eff_rate_hz,
						 (unsigned)hantek_channels(),
						 (unsigned)(st->duration_us / 1000));
				} else {
					*err = ESP_ERR_INVALID_STATE;
					snprintf(reply, sizeof(reply),
						 "raw send rc=%d", rc);
				}
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply),
				 "usage: scope.raw <bytes 1..%d>", KM_BULK_RAW_MAX);
		}
	} else if (strncmp(text, "scope.wf ", 8) == 0) {
		int points = 0, chunk = -1;
		int nfields = sscanf(text + 8, "%d %d", &points, &chunk);
		if (nfields >= 1 && points > 0 && points <= WF_POINTS_MAX) {
			if (nfields == 1) {
				if (wf_build((size_t)points) == 0) {
					size_t chunks = (s_view_len + WF_CHUNK_BYTES - 1) /
							WF_CHUNK_BYTES;
					snprintf(reply, sizeof(reply),
						 "wf p=%u c=%u ck=%08lx r=%lu",
						 (unsigned)s_view_points,
						 (unsigned)chunks,
						 (unsigned long)s_view_crc,
						 (unsigned long)s_view_rate_hz);
				} else {
					*err = ESP_ERR_INVALID_STATE;
					snprintf(reply, sizeof(reply),
						 "no capture (run scope.cap first)");
				}
			} else if (chunk >= 0) {
				if (!s_view_len || (size_t)points != s_view_points) {
					*err = ESP_ERR_INVALID_STATE;
					snprintf(reply, sizeof(reply),
						 "stale view (rerun scope.wf %d)", points);
				} else {
					size_t off = (size_t)chunk * WF_CHUNK_BYTES;
					if (off >= s_view_len) {
						*err = ESP_ERR_INVALID_ARG;
						snprintf(reply, sizeof(reply), "chunk %d out of range",
							 chunk);
					} else {
						size_t n = s_view_len - off;
						if (n > WF_CHUNK_BYTES) n = WF_CHUNK_BYTES;
						size_t o = (size_t)snprintf(
							reply, sizeof(reply), "wfi=%d|", chunk);
						o += b64_encode(s_view + off, n, reply + o);
						reply[o] = '\0';
					}
				}
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply),
				 "usage: scope.wf <points 1..%d> [chunk]", WF_POINTS_MAX);
		}
	} else {
		handled = false;
	}

	if (handled && result && result_size > 0) {
		snprintf(result, result_size, "%s", reply);
	}
	ESP_LOGI(TAG, "cmd rx done: handled=%d reply=\"%s\"",
		 handled ? 1 : 0, reply);
	return handled;
}

void scope_handle_text(const char *text)
{
	esp_err_t err = ESP_OK;
	char result[64] = {0};
	if (!scope_handle_command(text, &err, result, sizeof(result))) {
		ESP_LOGW(TAG, "unsupported command: \"%s\"", text ? text : "");
		return;
	}
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "command \"%s\" failed: %s (%s)", text,
			 esp_err_to_name(err), result);
		return;
	}
	ESP_LOGI(TAG, "cmd \"%s\" -> %s", text, result);
}
