#pragma once
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KM_BULK_MAGIC   0x4B4D6231u   /* "KMb1" */
#define KM_BULK_HDR_LEN 13
#define KM_BULK_TYPE_WF 1             /* waveform view (min/max pairs) */
#define KM_BULK_TYPE_RAW 2            /* raw capture bytes (interleaved ch) */

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  type;
    uint16_t seq;
    uint16_t len;
    uint32_t crc;                     /* crc32 of the payload */
} km_bulk_hdr_t;

/* Send `len` bytes as chunked bulk packets to the root. Returns 0 on
 * success, negative on error. *packets_out receives the packet count. */
int km_bulk_send(uint8_t type, const uint8_t *data, size_t len,
                 size_t *packets_out);

#ifdef __cplusplus
}
#endif
