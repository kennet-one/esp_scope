// SPDX-License-Identifier: MIT
// esp_scope: Hantek 6022BE oscilloscope node (ESP32-S3, USB host).
// Stage 1: standalone bring-up with a USB-serial console.
//   help            - list commands
//   scan            - state, VID/PID, config
//   cfg <s> <g> <c> - sample table idx (0..19), V/div idx (0..7), channels 1|2
//   cap <ms>        - capture + stats
//   dump <n>        - print n raw samples of the last capture
//   mon <ms>        - repeated captures until any key
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "usb/usb_host.h"
#include "hantek_fx2.h"

static const char *TAG = "main";

static void usb_lib_daemon_task(void *arg)
{
    (void)arg;
    while (1) {
        uint32_t flags = 0;
        esp_err_t err = usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "usb lib events: %s", esp_err_to_name(err));
            break;
        }
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            ESP_LOGI(TAG, "all clients deregistered");
        }
    }
    vTaskSuspend(NULL);
}

static void print_stats(const hantek_stats_t *st)
{
    printf("  samples=%lu  dur=%llums  min=%u max=%u mean=%.1f\n",
           (unsigned long)st->samples,
           (unsigned long long)(st->duration_us / 1000),
           st->min_raw, st->max_raw, st->mean_raw);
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

void app_main(void)
{
    printf("esp_scope: Hantek 6022BE node (stage 1)\n");

    usb_host_config_t host_config = {
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    esp_err_t err = usb_host_install(&host_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install: %s", esp_err_to_name(err));
        return;
    }
    xTaskCreatePinnedToCore(usb_lib_daemon_task, "usbd", 4096, NULL, 2, NULL, 0);
    hantek_init();
    xTaskCreatePinnedToCore(hantek_task, "hantek", 6144, NULL, 3, NULL, 0);

    char line[96];
    printf("type 'help'\n");
    while (1) {
        printf("> ");
        fflush(stdout);
        if (!fgets(line, sizeof(line), stdin)) break;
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
            while (1) {
                cmd_cap(ms);
                vTaskDelay(pdMS_TO_TICKS(250));
                // stop when a key was pressed (any pending input line)
                size_t buffered = 0;
                // best-effort non-blocking check via uart poll is not
                // portable here; run 20 iterations per command
                if (++c >= 20) break;
                (void)buffered;
            }
        } else {
            printf("?\n");
        }
        fflush(stdout);
    }
}
