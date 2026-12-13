/* km_mesh_netif.h — IP over the KeeMASH mesh (TCP-over-mesh, phase 2).
 *
 * Ethernet frames ride MESH_PROTO_AP / MESH_PROTO_STA esp_mesh packets;
 * the V2/bulk plane stays MESH_PROTO_BIN — the app's single mesh_rx_task
 * demuxes by data.proto and feeds km_netif_rx().
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_mesh.h"
#include "esp_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Root: bring up the mesh-side AP netif (10.0.0.1/16) with a DHCP
 * server for the children and lwip NAPT toward the LAN. Call after the
 * root has its own IP (static or DHCP) and the mesh is running. */
esp_err_t km_netif_root_start(void);

/* Child: replace the (unconnected) default wifi-sta netif with the
 * mesh-link STA netif and start the DHCP client. Call once the mesh
 * parent link is up. `default_sta` is the netif created by
 * esp_netif_create_default_wifi_mesh_netifs() (it is destroyed here). */
esp_err_t km_netif_node_start(esp_netif_t *default_sta);

/* Feed a received esp_mesh frame into lwip. Call from the app's
 * mesh_rx_task for packets with data.proto MESH_PROTO_AP (root) or
 * MESH_PROTO_STA (child). BIN packets never reach here. */
void km_netif_rx(mesh_addr_t *from, mesh_data_t *data);

/* Child: write the mesh STA IPv4 address (e.g. "10.0.0.5") into buf.
 * Returns false when the netif is down or has no IP yet. */
bool km_netif_sta_ip4(char *buf, size_t len);

/* Child: write the mesh STA gateway IPv4 into buf. Returns false when
 * no gateway is set (no default route — connect() to off-subnet
 * targets will time out). */
bool km_netif_sta_gw4(char *buf, size_t len);

/* Child: tell the netif glue the V2 root identity MAC. Once set, the
 * STA transmit routes frames P2P straight to the root (the proven V2
 * path) instead of the crash-prone MESH_DATA_TODS path. */
void km_netif_node_set_root(const uint8_t mac[6]);

/* NVS-persisted gate for the child STA netif (default enabled):
 * `scope.netif 0` disables km_netif_node_start on the next
 * boot/rejoin — a no-rebuild bisect switch for netif regressions. */
bool km_netif_node_enabled(void);
esp_err_t km_netif_node_set_enabled(bool enable);

/* Tunnel TX pacing: delay 1ms on every n-th frame (0 = no pacing,
 * 2 = conservative default). Runtime A/B knob for throughput work. */
void km_netif_set_tx_pacing(uint32_t every_nth);

#ifdef __cplusplus
}
#endif
