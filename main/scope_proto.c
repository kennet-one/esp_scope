// SPDX-License-Identifier: MIT
#include "scope_proto.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"

#include "hantek_fx2.h"

static const char *TAG = "scope_proto";

#define CAP_MS_MAX 10000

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
	snprintf(out, out_len,
		 "samples=%lu dur=%lums min=%u max=%u Vpp=%.1fmV mean=%+.1fmV f=%.0fHz",
		 (unsigned long)st->samples,
		 (unsigned long)(st->duration_us / 1000),
		 (unsigned)st->min_raw, (unsigned)st->max_raw,
		 st->vpp_mv, st->mean_mv, st->freq_hz);
}

static void cmd_status(char *reply, size_t reply_len)
{
	snprintf(reply, reply_len, "state=%s rate=%luS/s vid_pid=%04X buf=%u",
		 state_name(), (unsigned long)hantek_current_samplerate(),
		 (unsigned)hantek_vid_pid(),
		 (unsigned)hantek_last_capture_len());
}

bool scope_handle_command(const char *text, esp_err_t *err, char *result,
			  size_t result_size)
{
	if (!text) return false;
	esp_err_t local_err = ESP_OK;
	if (!err) err = &local_err;
	char reply[192] = "";
	bool handled = true;

	if (strcmp(text, "scope.status") == 0) {
		cmd_status(reply, sizeof(reply));
	} else if (strcmp(text, "scope.scan") == 0) {
		cmd_status(reply, sizeof(reply));
	} else if (strncmp(text, "scope.cfg ", 10) == 0) {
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
				snprintf(reply, sizeof(reply), "cfg rc=%d state=%s",
					 rc, state_name());
			}
		} else {
			*err = ESP_ERR_INVALID_ARG;
			snprintf(reply, sizeof(reply), "usage: scope.cfg <sIdx> <gIdx> <ch>");
		}
	} else if (strncmp(text, "scope.cap ", 10) == 0) {
		int ms = 0;
		if (sscanf(text + 10, "%d", &ms) == 1 && ms > 0 && ms <= CAP_MS_MAX) {
			hantek_stats_t stats;
			int rc = hantek_capture((uint32_t)ms, &stats, NULL, 0);
			if (rc == 0) {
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
	} else {
		handled = false;
	}

	if (handled && result && result_size > 0) {
		snprintf(result, result_size, "%s", reply);
	}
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
