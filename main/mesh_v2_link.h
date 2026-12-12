// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t mesh_v2_link_init(const char *tag, bool relay_eligible);
void mesh_v2_link_parent_connected(void);
void mesh_v2_link_parent_disconnected(void);
/* Re-enable the mesh log relay if it was persisted on (NVS): call once
 * the parent link is up so boot/OTA lines stream without manual select. */
void mesh_v2_link_log_relay_restore(void);
esp_err_t mesh_manual_reboot_schedule(uint16_t delay_ms, const char *reason);
/* Raw esp_mesh_send (dst == NULL or zero -> root). Bypasses the V2 tx
 * broker (246B cap) for the bulk channel: up to MESH_MPS (1472B) per
 * packet, 5s max block. */
esp_err_t mesh_v2_link_raw_send(const uint8_t dst[6], const void *packet,
				size_t packet_length);
