/* KM bulk channel v0: big esp_mesh_send packets straight to the root.
 *
 * The V2 control plane caps frames at MESH_V2_PACKET_MAX (246B) - fine for
 * commands, hopeless for waveforms (the log-line pump moved 2KB of view in
 * 32x 150-char console lines, ~100+s over the air). esp_mesh itself carries
 * up to MESH_MPS (1472B) per packet over the WiFi tree, so the bulk channel
 * rides the SAME esp_mesh transport with 1440B payloads and a 13B header:
 * 2048B of waveform = 2 packets, delivered in a second.
 *
 * Packet: [magic "KMb1"][type][seq][len][crc32(payload)][payload]
 * seq==0 starts a new transfer on the receiver (resets its ring).
 */
#include "bulk_tx.h"
#include "mesh_v2_link.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "keemash_mesh_hooks.h"

static const char *TAG = "bulk_tx";

#define KM_BULK_CHUNK 1440

static uint32_t bulk_crc32(const uint8_t *data, size_t len)
{
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        c ^= data[i];
        for (int k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(c & 1)));
    }
    return c ^ 0xFFFFFFFFu;
}

int km_bulk_send(uint8_t type, const uint8_t *data, size_t len,
                 size_t *packets_out)
{
    if (!data && len) return -1;
    const uint8_t root[6] = {0};   // esp_mesh P2P to-root convention
    uint8_t pkt[KM_BULK_HDR_LEN + KM_BULK_CHUNK];
    uint16_t seq = 0;
    size_t off = 0, pkts = 0;
    const int64_t t0 = esp_timer_get_time();
    while (off < len) {
        size_t n = len - off;
        if (n > KM_BULK_CHUNK) n = KM_BULK_CHUNK;
        km_bulk_hdr_t *h = (km_bulk_hdr_t *)pkt;
        h->magic = KM_BULK_MAGIC;
        h->type = type;
        h->seq = seq;
        h->len = (uint16_t)n;
        h->crc = bulk_crc32(data + off, n);
        memcpy(pkt + KM_BULK_HDR_LEN, data + off, n);
        esp_err_t err = mesh_v2_link_raw_send(root, pkt,
                                              KM_BULK_HDR_LEN + n);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "bulk send seq=%u failed: %s", seq,
                     esp_err_to_name(err));
            return -2;
        }
        off += n;
        seq++;
        pkts++;
        /* keep the mesh RX breathing between full-MTU bursts */
        if (off < len) vTaskDelay(pdMS_TO_TICKS(4));
    }
    if (packets_out) *packets_out = pkts;
    ESP_LOGI(TAG, "bulk type=%u len=%u pkts=%u in %lld ms", type,
             (unsigned)len, (unsigned)pkts,
             (esp_timer_get_time() - t0) / 1000);
    return 0;
}
