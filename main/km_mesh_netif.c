/* km_mesh_netif.c — IP over the KeeMASH mesh (TCP-over-mesh, phase 2).
 *
 * Ported from esp-idf examples/mesh/ip_internal_network/main/mesh_netif.c
 * (Espressif, Public Domain / CC0) and adapted for KeeMASH:
 *  - no self-owned receive task: the app's single mesh_rx_task demuxes
 *    by data.proto (MESH_PROTO_BIN = V2/bulk plane; MESH_PROTO_AP/STA =
 *    this glue) and calls km_netif_rx();
 *  - netif MTU pinned to 1458 = MESH_MPS(1472) - 14B eth header, so lwip
 *    never emits frames the mesh cannot carry (the stock example omits
 *    this and only survives small MQTT packets);
 *  - root: mesh AP netif 10.0.0.1/16 + DHCP server + lwip NAPT toward
 *    the LAN; children reach the outside world through the root.
 *  - child: mesh-link STA netif + DHCP client -> 10.0.0.x.
 */
#include "km_mesh_netif.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_mesh.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/ip4_addr.h"
#include "dhcpserver/dhcpserver.h"
#include "nvs.h"
#if IP_NAPT
#include "lwip/lwip_napt.h"
#endif

/* Full-size frames died at tunnel_send (2026-12-13): eth 14B + MTU
 * 1458 = 1472B frame + 2B magic = 1474 > esp_mesh_send cap 1472.
 * MTU 1454 -> eth 1468 + 2 = 1470 = exact fit. */
#define KM_NETIF_MTU      1454
#define KM_RTBL_ENTRIES   50     /* CONFIG_MESH_ROUTE_TABLE_SIZE */

static const char *TAG = "km_netif";

static const esp_netif_ip_info_t k_mesh_subnet = {
    .ip      = { .addr = ESP_IP4TOADDR(10, 0, 0, 1) },
    .gw      = { .addr = ESP_IP4TOADDR(10, 0, 0, 1) },
    .netmask = { .addr = ESP_IP4TOADDR(255, 255, 0, 0) },
};

typedef struct km_netif_driver {
    esp_netif_driver_base_t base;
    uint8_t sta_mac[6];
} km_netif_driver_t;

static esp_netif_t *s_netif_ap  = NULL;   /* root: mesh-side AP netif   */
static esp_netif_t *s_netif_sta = NULL;   /* child: mesh-side STA netif */
static bool s_is_root = false;

/* V2 root identity: once known, child TX routes frames P2P straight to
 * the root MAC — the same esp_mesh_send(MESH_DATA_P2P) path the V2
 * broker exercises 24/7. The stock MESH_DATA_TODS path (used as the
 * fallback) reliably corrupts the closed mesh lib under load on this
 * topology: three coredumps 13.12 show the libmesh 'MNWK' task jumping
 * to garbage/PSRAM addresses ~1s into a TCP blast, on three different
 * builds (async/match/pacing) — TODS itself is the trigger, not the
 * pacing or the command context. */
static uint8_t s_root_mac[6] = {0};
static volatile bool s_root_known = false;

/* ---------------- transmit paths ---------------- */

/* KM wire format: IP-over-mesh frames ride INSIDE MESH_PROTO_BIN
 * packets — [0x4B 0x4D | raw eth frame] — demultiplexed by magic in
 * the app's mesh_rx_task before the V2 branch. Rationale (13.12,
 * three coredumps): libmesh's own AP/STA-proto internal IP plane
 * ('ip_internal_network' example feature) corrupts its state and
 * panics the closed 'MNWK' task ~1s into any sustained flow on this
 * topology — every scope.tcp run, on three different builds. The
 * BIN proto plane is what the whole KeeMASH fleet runs 24/7 (and the
 * 1440B bulk channel proved large BIN frames E2E), so the netif
 * frames tunnel through it instead. The libmesh AP/STA-proto plane is
 * never touched on the wire again. */
#define KM_NETIF_MAGIC0 0x4B
#define KM_NETIF_MAGIC1 0x4D

static esp_err_t tunnel_send(const uint8_t dst[6], const void *frame,
                             size_t len)
{
    if (len < 14 || len > 1470 - 2)
        return ESP_ERR_INVALID_ARG;
    uint8_t *buf = malloc(2 + len);
    if (!buf)
        return ESP_ERR_NO_MEM;
    buf[0] = KM_NETIF_MAGIC0;
    buf[1] = KM_NETIF_MAGIC1;
    memcpy(buf + 2, frame, len);
    mesh_data_t data = {
        .data = buf,
        .size = 2 + len,
        .proto = MESH_PROTO_BIN,
        .tos = MESH_TOS_P2P,
    };
    esp_err_t err;
    if (dst) {
        mesh_addr_t a;
        memcpy(a.addr, dst, sizeof(a.addr));
        err = esp_mesh_send(&a, &data, MESH_DATA_P2P, NULL, 0);
    } else {
        /* no dst: only valid once the V2 root identity is known */
        if (!s_root_known) {
            free(buf);
            return ESP_ERR_INVALID_STATE;
        }
        mesh_addr_t a;
        memcpy(a.addr, s_root_mac, sizeof(a.addr));
        err = esp_mesh_send(&a, &data, MESH_DATA_P2P, NULL, 0);
    }
    free(buf);
    return err;
}

/* root AP -> child: P2P to the dst MAC from the eth header;
 * broadcast fans out over the mesh routing table */
static esp_err_t root_ap_transmit(void *h, void *buffer, size_t len)
{
    static const uint8_t bcast[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    (void)h;
    /* Pace mesh TX (broker rc.16 lesson + 13.12): lwIP pushes at full
     * speed; the mesh adapter mutex goes hot and libmesh corrupts
     * under sustained back-to-back sends. 1ms every 2nd frame. */
    static uint32_t s_tx_frames = 0;
    if ((s_tx_frames++ & 0x1) == 0)
        vTaskDelay(1);
    const uint8_t *dst = (const uint8_t *)buffer;
    if (memcmp(dst, bcast, 6) == 0) {
        static mesh_addr_t table[KM_RTBL_ENTRIES];
        int n = 0;
        esp_mesh_get_routing_table(table, sizeof(table), &n);
        esp_err_t err = ESP_OK;
        for (int i = 0; i < n; i++) {
            esp_err_t e = tunnel_send(table[i].addr, buffer, len);
            if (e != ESP_OK)
                err = e;
        }
        return err;
    }
    return tunnel_send(dst, buffer, len);
}

static esp_err_t root_ap_transmit_wrap(void *h, void *buffer, size_t len,
                                       void *netstack_buf)
{
    (void)netstack_buf;
    return root_ap_transmit(h, buffer, len);
}

/* child STA -> root -> LAN: tunneled to the root (V2 identity MAC);
 * never MESH_DATA_TODS / MESH_PROTO_AP on the wire (see tunnel_send).
 * TX pacing: 1ms on every s_tx_pace_every-th frame. Runtime-tunable via
 * km_netif_set_tx_pacing() (scope.pace command): 0 disables pacing,
 * 2 = the conservative default (rc.16/libmesh lesson). */
static uint32_t s_tx_pace_every = 2;
void km_netif_set_tx_pacing(uint32_t every_nth)
{
    s_tx_pace_every = every_nth > 8 ? 8 : every_nth;
}

static esp_err_t node_sta_transmit(void *h, void *buffer, size_t len)
{
    (void)h;
    static uint32_t s_tx_frames = 0;
    if (s_tx_pace_every && (s_tx_frames++ % s_tx_pace_every) == 0)
        vTaskDelay(1);
    return tunnel_send(NULL, buffer, len);
}

static esp_err_t node_sta_transmit_wrap(void *h, void *buffer, size_t len,
                                        void *netstack_buf)
{
    (void)netstack_buf;
    return node_sta_transmit(h, buffer, len);
}

static void netif_free(void *h, void *buffer)
{
    (void)h;
    free(buffer);
}

/* ---------------- driver attach ---------------- */

static esp_err_t driver_attach_ap(esp_netif_t *netif, void *args)
{
    km_netif_driver_t *drv = args;
    drv->base.netif = netif;
    esp_netif_driver_ifconfig_t ifcfg = {
        .handle = drv,
        .transmit = root_ap_transmit,
        .transmit_wrap = root_ap_transmit_wrap,
        .driver_free_rx_buffer = netif_free,
    };
    return esp_netif_set_driver_config(netif, &ifcfg);
}

static esp_err_t driver_attach_node(esp_netif_t *netif, void *args)
{
    km_netif_driver_t *drv = args;
    drv->base.netif = netif;
    esp_netif_driver_ifconfig_t ifcfg = {
        .handle = drv,
        .transmit = node_sta_transmit,
        .transmit_wrap = node_sta_transmit_wrap,
        .driver_free_rx_buffer = netif_free,
    };
    return esp_netif_set_driver_config(netif, &ifcfg);
}

static km_netif_driver_t *km_driver_alloc(esp_err_t (*attach)(esp_netif_t *, void *))
{
    km_netif_driver_t *drv = calloc(1, sizeof(*drv));
    if (!drv) {
        ESP_LOGE(TAG, "driver alloc failed");
        return NULL;
    }
    drv->base.post_attach = attach;
    esp_wifi_get_mac(WIFI_IF_STA, drv->sta_mac);
    return drv;
}

/* ---------------- public API ---------------- */

esp_err_t km_netif_root_start(void)
{
    if (s_netif_ap)
        return ESP_OK;
    s_is_root = true;
    ESP_LOGI(TAG, "root_start: creating mesh AP netif");

    esp_netif_inherent_config_t base = ESP_NETIF_INHERENT_DEFAULT_WIFI_AP();
    base.if_desc = "km_mesh_ap";
    /* the stock ifkey WIFI_AP_DEF is already taken by the mesh's own AP
     * netif -> esp_netif_new() silently returns NULL (caught live with
     * the 2026-12-12 diagnostics); use a unique key */
    base.if_key = "km_mesh_ap";
    base.ip_info = &k_mesh_subnet;
    esp_netif_config_t cfg = {
        .base = &base,
        .driver = NULL,
        .stack = ESP_NETIF_NETSTACK_DEFAULT_WIFI_AP,
    };
    s_netif_ap = esp_netif_new(&cfg);
    if (!s_netif_ap) {
        ESP_LOGE(TAG, "esp_netif_new(AP) returned NULL (key clash / no mem)");
        return ESP_ERR_NO_MEM;
    }

    km_netif_driver_t *drv = km_driver_alloc(driver_attach_ap);
    if (!drv)
        return ESP_ERR_NO_MEM;
    esp_err_t att = esp_netif_attach(s_netif_ap, drv);
    if (att != ESP_OK) {
        ESP_LOGE(TAG, "esp_netif_attach(AP) failed: %s", esp_err_to_name(att));
        return att;
    }

    /* DHCP server for the mesh subnet; DNS = our LAN router */
    esp_netif_dns_info_t dns;
    memset(&dns, 0, sizeof(dns));
    dns.ip.type = IPADDR_TYPE_V4;
    dns.ip.u_addr.ip4.addr = ESP_IP4TOADDR(192, 168, 1, 1);
    dhcps_offer_t dns_offer = OFFER_DNS;
    esp_err_t opt = esp_netif_dhcps_option(s_netif_ap, ESP_NETIF_OP_SET,
                                           ESP_NETIF_DOMAIN_NAME_SERVER,
                                           &dns_offer, sizeof(dns_offer));
    if (opt != ESP_OK)
        ESP_LOGW(TAG, "dhcps_option(DNS) failed: %s (non-fatal)",
                 esp_err_to_name(opt));
    esp_err_t dns_set = esp_netif_set_dns_info(s_netif_ap,
                                               ESP_NETIF_DNS_MAIN, &dns);
    if (dns_set != ESP_OK)
        ESP_LOGW(TAG, "set_dns_info failed: %s (non-fatal)",
                 esp_err_to_name(dns_set));
    esp_err_t dhcps = esp_netif_dhcps_start(s_netif_ap);
    if (dhcps != ESP_OK) {
        /* graceful: a rebooting root must never abort() inside netif
         * init — the root is the mesh single point of failure */
        ESP_LOGE(TAG, "dhcps_start failed: %s", esp_err_to_name(dhcps));
        return dhcps;
    }

    uint8_t ap_mac[6];
    esp_wifi_get_mac(WIFI_IF_AP, ap_mac);
    esp_netif_set_mac(s_netif_ap, ap_mac);
    esp_netif_action_start(s_netif_ap, NULL, 0, NULL);
    esp_err_t ap_mtu = esp_netif_set_mtu(s_netif_ap, KM_NETIF_MTU);
    if (ap_mtu != ESP_OK)
        ESP_LOGW(TAG, "set_mtu failed: %s (non-fatal)",
                 esp_err_to_name(ap_mtu));

#if IP_NAPT
    ip_napt_enable(k_mesh_subnet.ip.addr, 1);
#endif
    ESP_LOGI(TAG, "mesh AP netif up: 10.0.0.1/16, DHCP + NAPT, MTU %d",
             KM_NETIF_MTU);
    return ESP_OK;
}

esp_err_t km_netif_node_start(esp_netif_t *default_sta)
{
    if (s_netif_sta)
        return ESP_OK;
    s_is_root = false;

    /* replace the default (never-connected) wifi-sta netif */
    if (default_sta) {
        esp_netif_action_disconnected(default_sta, NULL, 0, NULL);
        esp_wifi_clear_default_wifi_driver_and_handlers(default_sta);
        esp_netif_destroy(default_sta);
    }

    esp_netif_inherent_config_t base = ESP_NETIF_INHERENT_DEFAULT_WIFI_STA();
    base.if_desc = "km_mesh_sta";
    base.if_key = "km_mesh_sta";   /* unique: avoid WIFI_STA_DEF clashes */
    esp_netif_config_t cfg = {
        .base = &base,
        .driver = NULL,
        .stack = ESP_NETIF_NETSTACK_DEFAULT_WIFI_STA,
    };
    s_netif_sta = esp_netif_new(&cfg);
    if (!s_netif_sta) {
        ESP_LOGE(TAG, "node_start: esp_netif_new(STA) returned NULL");
        return ESP_ERR_NO_MEM;
    }

    km_netif_driver_t *drv = km_driver_alloc(driver_attach_node);
    if (!drv) {
        esp_netif_destroy(s_netif_sta);
        s_netif_sta = NULL;
        return ESP_ERR_NO_MEM;
    }
    esp_err_t att = esp_netif_attach(s_netif_sta, drv);
    if (att != ESP_OK) {
        ESP_LOGE(TAG, "node_start: esp_netif_attach: %s",
                 esp_err_to_name(att));
        esp_netif_destroy(s_netif_sta);
        s_netif_sta = NULL;
        return att;
    }

    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    esp_netif_set_mac(s_netif_sta, mac);
    esp_netif_action_start(s_netif_sta, NULL, 0, NULL);
    esp_netif_action_connected(s_netif_sta, NULL, 0, NULL);
    /* The DHCP client starts HERE, automatically: the inherent STA config
     * carries the ESP_NETIF_DHCP_CLIENT flag and esp_netif_action_connected()
     * starts the client when the flag is set (esp_netif_handlers.c). An
     * explicit esp_netif_dhcpc_start() at this point returns
     * ESP_ERR_ESP_NETIF_DHCP_ALREADY_STARTED — under ESP_ERROR_CHECK that
     * abort()ed the node inside the OTA self-confirm window, so the
     * bootloader silently rolled the scope back to the old slot and the
     * whole phase-2 image "disappeared" (2026-12-12). Never re-add it. */
    esp_err_t sta_mtu = esp_netif_set_mtu(s_netif_sta, KM_NETIF_MTU);
    if (sta_mtu != ESP_OK)
        ESP_LOGW(TAG, "node_start: set_mtu: %s (non-fatal)",
                 esp_err_to_name(sta_mtu));

    ESP_LOGI(TAG, "mesh STA netif up: DHCP client (auto), MTU %d",
             KM_NETIF_MTU);
    return ESP_OK;
}

bool km_netif_sta_ip4(char *buf, size_t len)
{
    if (!buf || len < 16 || !s_netif_sta)
        return false;
    esp_netif_ip_info_t ip;
    if (esp_netif_get_ip_info(s_netif_sta, &ip) != ESP_OK)
        return false;
    if (ip.ip.addr == 0)
        return false;
    snprintf(buf, len, IPSTR, IP2STR(&ip.ip));
    return true;
}

bool km_netif_sta_gw4(char *buf, size_t len)
{
    if (!buf || len < 16 || !s_netif_sta)
        return false;
    esp_netif_ip_info_t ip;
    if (esp_netif_get_ip_info(s_netif_sta, &ip) != ESP_OK)
        return false;
    snprintf(buf, len, IPSTR, IP2STR(&ip.gw));
    return ip.gw.addr != 0;
}

void km_netif_node_set_root(const uint8_t mac[6])
{
    if (!mac)
        return;
    static const uint8_t zero[6] = {0};
    if (memcmp(mac, zero, 6) == 0)
        return;
    memcpy(s_root_mac, mac, sizeof(s_root_mac));
    s_root_known = true;
}

bool km_netif_node_enabled(void)
{
    nvs_handle_t h;
    uint8_t v = 1;   /* default: enabled */
    if (nvs_open("km_link", NVS_READONLY, &h) == ESP_OK) {
        (void)nvs_get_u8(h, "netif", &v);
        nvs_close(h);
    }
    return v != 0;
}

esp_err_t km_netif_node_set_enabled(bool enable)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open("km_link", NVS_READWRITE, &h);
    if (err != ESP_OK)
        return err;
    err = nvs_set_u8(h, "netif", enable ? 1 : 0);
    if (err == ESP_OK)
        err = nvs_commit(h);
    nvs_close(h);
    return err;
}

void km_netif_rx(mesh_addr_t *from, mesh_data_t *data)
{
    (void)from;
    esp_netif_t *netif = s_is_root ? s_netif_ap : s_netif_sta;
    if (!netif || !data || !data->data)
        return;
    /* app demuxer feeds only KM-tunneled frames here (BIN + magic,
     * see tunnel_send); a stray proto-AP/STA frame must never reach
     * lwIP through the libmesh IP plane again */
    if (data->proto != MESH_PROTO_BIN)
        return;
    if (data->size < 2 + 14 || data->data[0] != KM_NETIF_MAGIC0 ||
        data->data[1] != KM_NETIF_MAGIC1)
        return;
    const uint8_t *frame = data->data + 2;
    size_t len = data->size - 2;

    /* CRITICAL (crash-loop 2026-12-12, coredump: panic in libmesh task,
     * esp_psram_check_ptr_addr, reset_reason=4): wlanif_input ->
     * esp_pbuf_allocate wraps `buffer` in a zero-copy PBUF_REF pbuf and
     * lwIP processes it ASYNCHRONOUSLY in tcpip_thread, freeing it later
     * via driver_free_rx_buffer(eb). Handing the mesh rx task's STACK
     * buffer here means lwIP reads a frame that is being overwritten
     * under it -> corrupted frames -> heap damage -> random panics.
     * The correct custom-driver contract: a private heap copy, passed
     * as BOTH buffer and eb, freed by our netif_free after lwIP is done. */
    void *copy = malloc(len);
    if (!copy)
        return;
    memcpy(copy, frame, len);
    esp_netif_receive(netif, copy, len, copy);
}
