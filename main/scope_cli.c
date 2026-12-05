// SPDX-License-Identifier: MIT
// esp_scope local console CLI (stage-1 command set), now a task so the mesh
// stack owns app_main. Reads UART0 via the CH343 bridge when it is attached;
// harmless idle loop when the OTG adapter covers the console port.
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_timer.h"

#include "hantek_fx2.h"
#include "scope_proto.h"

static const char *TAG = "scope_cli";

static void print_stats(const hantek_stats_t *st)
{
	printf("  samples=%lu  dur=%llums  min=%u max=%u mean=%.1f\n",
	       (unsigned long)st->samples,
	       (unsigned long long)(st->duration_us / 1000),
	       (unsigned)st->min_raw, (unsigned)st->max_raw, st->mean_raw);
	printf("  Vpp=%.1fmV  mean=%+.1fmV  freq~%.0fHz\n",
	       st->vpp_mv, st->mean_mv, st->freq_hz);
}

static void cmd_scan(void)
{
	const char *state = "?";
	switch (hantek_state()) {
	case HANTEK_STATE_NO_DEVICE: state = "no device"; break;
	case HANTEK_STATE_BOOTLOADING: state = "uploading fw"; break;
	case HANTEK_STATE_READY: state = "READY"; break;
	}
	printf("state: %s, rate: %lu S/s, buf: %u bytes captured\n",
	       state, (unsigned long)hantek_current_samplerate(),
	       (unsigned)hantek_last_capture_len());
}

static void cmd_cap(uint32_t ms)
{
	hantek_stats_t st;
	int rc = hantek_capture(ms, &st, NULL, 0);
	if (rc == 0) print_stats(&st);
	else printf("capture failed: %d\n", rc);
}

static void cmd_dump(size_t n)
{
	const uint8_t *buf = hantek_last_capture();
	size_t len = hantek_last_capture_len();
	if (!buf || !len) { printf("no capture\n"); return; }
	if (n > len) n = len;
	for (size_t i = 0; i < n; i++)
		printf("%3u%c", buf[i], ((i + 1) % 16 == 0) ? '\n' : ' ');
	printf("\n");
}

void scope_cli_task(void *argument)
{
	(void)argument;
	char line[96];
	printf("esp_scope console ready. type 'help'\n");
	while (1) {
		printf("> ");
		fflush(stdout);
		if (!fgets(line, sizeof(line), stdin)) {
			// No console attached (OTG covers the port): idle quietly.
			vTaskDelay(pdMS_TO_TICKS(5000));
			continue;
		}
		char cmd[16]; int a = -1, b = -1, c = -1;
		int n = sscanf(line, "%15s %d %d %d", cmd, &a, &b, &c);
		if (n <= 0) continue;
		if (!strcmp(cmd, "help")) {
			printf("scan | cfg <sIdx> <gIdx> <ch> | cap <ms> | dump <n> | mon <ms>\n");
		} else if (!strcmp(cmd, "scan")) {
			cmd_scan();
		} else if (!strcmp(cmd, "cfg") && n >= 4) {
			int rc = hantek_cfg_table((uint8_t)a, (uint8_t)b, (uint8_t)c);
			printf("cfg: %d\n", rc);
		} else if (!strcmp(cmd, "cap") && n >= 2) {
			cmd_cap((uint32_t)a);
		} else if (!strcmp(cmd, "dump") && n >= 2) {
			cmd_dump((size_t)a);
		} else if (!strcmp(cmd, "mon") && n >= 2) {
			uint32_t ms = (uint32_t)a;
			for (int i = 0; i < 20; i++) {
				cmd_cap(ms);
				vTaskDelay(pdMS_TO_TICKS(250));
			}
		} else {
			printf("?\n");
		}
		fflush(stdout);
	}
}
