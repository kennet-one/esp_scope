// SPDX-License-Identifier: Apache-2.0
#include "mesh_v2_link.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_mesh.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "keemash_mesh_hooks.h"
#include "keemash_mesh_log_stream.h"
#include "keemash_mesh_node.h"
#include "keemash_mesh_tx_broker.h"
#include "scope_proto.h"
#include "mesh_log_stream.h"
#include "mesh_proto.h"
#include "mesh_time_sync.h"

static const char *TAG = "mesh_link";
static keemash_mesh_tx_broker_t *s_tx_broker;
static volatile bool s_parent_connected;

static void log_relay_persist(bool enable)
{
	nvs_handle_t h;
	if (nvs_open("km_link", NVS_READWRITE, &h) != ESP_OK)
		return;
	(void)nvs_set_u8(h, "logrelay", enable ? 1 : 0);
	(void)nvs_commit(h);
	nvs_close(h);
}
static TaskHandle_t s_reboot_task;

typedef struct {
	uint16_t delay_ms;
	char reason[32];
} reboot_request_t;

static bool mac_is_zero(const uint8_t mac[6])
{
	static const uint8_t zero[6] = {0};
	return !mac || memcmp(mac, zero, sizeof(zero)) == 0;
}

static esp_err_t raw_mesh_send(void *user, const uint8_t destination_mac[6],
			       const void *packet, size_t packet_length)
{
	(void)user;
	if (!s_parent_connected) return ESP_ERR_INVALID_STATE;
	mesh_addr_t destination = {0};
	if (!mac_is_zero(destination_mac)) {
		memcpy(destination.addr, destination_mac, sizeof(destination.addr));
	}
	mesh_data_t data = {
		.data = (uint8_t *)packet,
		.size = packet_length,
		.proto = MESH_PROTO_BIN,
		.tos = MESH_TOS_P2P,
	};
	return esp_mesh_send(&destination, &data, MESH_DATA_P2P, NULL, 0);
}

esp_err_t mesh_v2_link_raw_send(const uint8_t dst[6], const void *packet,
				size_t packet_length)
{
	return raw_mesh_send(NULL, dst, packet, packet_length);
}

esp_err_t mesh_v2_link_init(const char *tag, bool relay_eligible)
{
	if (!s_tx_broker) {
		keemash_mesh_tx_broker_config_t config = {
			.slots = 32,
			.control_reserved_slots = 4,
			.max_packet_size = 512,
			.task_stack_words = 4608,
			.task_priority = 7,
			.task_name = "mesh_tx",
			.raw_send = raw_mesh_send,
		};
		esp_err_t err = keemash_mesh_tx_broker_init(&s_tx_broker, &config);
		if (err != ESP_OK) return err;
	}
	mesh_v2_node_set_relay_eligible(relay_eligible);
	mesh_v2_node_init(tag);
	return keemash_mesh_log_stream_init(tag);
}

void mesh_v2_link_parent_connected(void)
{
	s_parent_connected = true;
	mesh_v2_node_on_mesh_connected();
	keemash_mesh_log_stream_on_mesh_connected();
}

void mesh_v2_link_parent_disconnected(void)
{
	s_parent_connected = false;
	mesh_v2_node_on_mesh_disconnected();
	keemash_mesh_log_stream_on_mesh_disconnected();
}

esp_err_t keemash_mesh_transport_send(const uint8_t destination[6],
				      const void *packet, size_t packet_length)
{
	if (!packet || packet_length == 0) return ESP_ERR_INVALID_ARG;
	if (!s_tx_broker) return ESP_ERR_INVALID_STATE;
	return keemash_mesh_tx_broker_submit_auto(s_tx_broker, destination, packet,
						  packet_length);
}

void keemash_mesh_get_local_mac(uint8_t mac[6])
{
	(void)esp_wifi_get_mac(WIFI_IF_STA, mac);
}

bool keemash_mesh_node_on_control_command(const char *text)
{
	esp_err_t err = ESP_OK;
	return scope_handle_command(text, &err, NULL, 0) && err == ESP_OK;
}

static void reboot_task(void *argument)
{
	reboot_request_t request = *(reboot_request_t *)argument;
	vPortFree(argument);
	ESP_LOGW(TAG, "manual reboot in %u ms: %s", (unsigned)request.delay_ms,
		 request.reason);
	vTaskDelay(pdMS_TO_TICKS(request.delay_ms));
	esp_restart();
}

esp_err_t mesh_manual_reboot_schedule(uint16_t delay_ms, const char *reason)
{
	if (s_reboot_task) return ESP_ERR_INVALID_STATE;
	reboot_request_t *request = pvPortMalloc(sizeof(*request));
	if (!request) return ESP_ERR_NO_MEM;
	request->delay_ms = delay_ms;
	snprintf(request->reason, sizeof(request->reason), "%s",
		 reason ? reason : "manual");
	if (xTaskCreate(reboot_task, "manual_reboot", 2048, request, 5,
			&s_reboot_task) != pdPASS) {
		vPortFree(request);
		s_reboot_task = NULL;
		return ESP_ERR_NO_MEM;
	}
	return ESP_OK;
}

bool keemash_mesh_node_on_control_command_result(const char *text, uint8_t *status,
						 char *result,
						 size_t result_size)
{
	if (!text) return false;
	if (strcmp(text, "system.reboot") == 0) {
		esp_err_t err = mesh_manual_reboot_schedule(1200, "reliable control");
		if (status) {
			*status = err == ESP_OK ? MESH_V2_CONTROL_STATUS_OK
					       : MESH_V2_CONTROL_STATUS_FAILED;
		}
		if (result && result_size > 0) {
			snprintf(result, result_size, "%s",
				 err == ESP_OK ? "manual reboot accepted"
					       : "manual reboot busy");
		}
		return true;
	}

	esp_err_t command_error = ESP_OK;
	if (!scope_handle_command(text, &command_error, result, result_size)) {
		return false;
	}
	if (status) {
		*status = command_error == ESP_OK ? MESH_V2_CONTROL_STATUS_OK
						 : MESH_V2_CONTROL_STATUS_FAILED;
	}
	if (command_error != ESP_OK && result && result_size > 0 && !result[0]) {
		snprintf(result, result_size, "%s", esp_err_to_name(command_error));
	}
	return true;
}

void keemash_mesh_node_on_log_ctrl(bool enable)
{
	mesh_log_ctrl_packet_t control = {0};
	control.h.magic = MESH_PKT_MAGIC;
	control.h.version = MESH_PKT_VERSION;
	control.h.type = MESH_LOG_TYPE_CTRL;
	control.enable = enable ? 1 : 0;
	(void)mesh_log_stream_handle_rx(&control, sizeof(control));
	/* OTA-process visibility: persist the opt-in so a node that reboots
	 * (e.g. right after an OTA) re-subscribes by itself — the boot,
	 * OTA receiver and self-confirm lines then reach the root's buffer
	 * without a manual /select. */
	log_relay_persist(enable);
}

void mesh_v2_link_log_relay_restore(void)
{
	nvs_handle_t h;
	uint8_t v = 0;
	if (nvs_open("km_link", NVS_READONLY, &h) == ESP_OK) {
		(void)nvs_get_u8(h, "logrelay", &v);
		nvs_close(h);
	}
	if (v)
		keemash_mesh_node_on_log_ctrl(true);
}

uint32_t keemash_mesh_node_v1_ok_age_ms(void)
{
	return mesh_log_stream_tx_accepted_age_ms();
}

bool keemash_mesh_node_log_stream_enabled(void)
{
	return mesh_log_stream_enabled();
}

void keemash_mesh_node_on_time_sync(const mesh_v2_time_payload_t *time_sync)
{
	(void)mesh_time_sync_apply_v2(time_sync);
}
