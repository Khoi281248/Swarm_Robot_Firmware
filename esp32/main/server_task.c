/**
 * @file    : server_task.c
 * @brief   : Exchange robot state and target with the server over the mesh.
 *
 * Every CONFIG_SWARM_SERVER_PERIOD_MS each robot reports its state and gets its
 * target back:
 *   root : HTTP request to the server directly.
 *   node : state --esp_mesh_send(TODS)--> root --HTTP--> server,
 *          target <--esp_mesh_send(FROMDS)-- root.
 *
 * HTTP API (see server/swarm_server.py):
 *   POST /robot/<mac>   {"x":..,"y":..,"theta":..,"v":..,"link":0|1}
 *   200                 "0" (idle) or "1 <x> <y> <theta> <n> <x1> <y1> ..."
 *                       (final goal, then other robots and obstacles)
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_mesh.h"
#include "esp_netif.h"
#include "hardware_protocol.h"
#include "mesh_net.h"
#include "server_task.h"
#include "stm32_link.h"

#define HTTP_TIMEOUT_MS		500
#define RECV_TIMEOUT_MS		500

static const char *TAG = "server";

/* "0" or "1 <x> <y> <theta> [<n> <x1> <y1> ... <xn> <yn>]" */
static bool parse_target(const char *s, robot_target_msg_t *target)
{
	unsigned cmd;
	int used = 0;

	memset(target, 0, sizeof(*target));
	if (sscanf(s, "%u%n", &cmd, &used) != 1)
		return false;
	if (cmd == ROBOT_CMD_IDLE)
		return true;
	if (cmd != ROBOT_CMD_GOAL)
		return false;
	s += used;
	if (sscanf(s, "%f %f %f%n", &target->x, &target->y, &target->theta, &used) != 3)
		return false;
	target->cmd = ROBOT_CMD_GOAL;

	unsigned n;
	int k;
	s += used;
	if (sscanf(s, "%u%n", &n, &k) != 1)
		return true;		/* no neighbours known */
	s += k;
	for (unsigned i = 0; i < n && i < ROBOT_MAX_NEIGHBOURS; i++) {
		if (sscanf(s, "%f %f%n", &target->neighbours[i][0],
				&target->neighbours[i][1], &k) != 2)
			return false;
		s += k;
		target->n_neighbours = (uint8_t)(i + 1);
	}
	return true;
}

/* Perform one HTTP exchange for the robot with this MAC address.
 * Each calling task owns its client, the connection is kept alive */
static bool http_exchange(esp_http_client_handle_t client, const uint8_t mac[6],
		const robot_state_msg_t *state, robot_target_msg_t *target)
{
	char url[128], body[160], answer[512];

	snprintf(url, sizeof(url), "http://%s:%d/robot/%02x%02x%02x%02x%02x%02x",
			CONFIG_SWARM_SERVER_IP, CONFIG_SWARM_SERVER_PORT, MAC2STR(mac));
	int len = snprintf(body, sizeof(body),
			"{\"x\":%.4f,\"y\":%.4f,\"theta\":%.4f,\"v\":%.4f,\"link\":%u}",
			state->x, state->y, state->theta, state->v, state->link_ok);
	if (len >= (int)sizeof(body))
		return false;

	esp_http_client_set_url(client, url);
	esp_http_client_set_method(client, HTTP_METHOD_POST);
	esp_http_client_set_header(client, "Content-Type", "application/json");

	bool ok = false;
	if (esp_http_client_open(client, len) == ESP_OK
			&& esp_http_client_write(client, body, len) == len
			&& esp_http_client_fetch_headers(client) >= 0
			&& esp_http_client_get_status_code(client) == 200) {
		int n = esp_http_client_read_response(client, answer, sizeof(answer) - 1);
		if (n > 0) {
			answer[n] = '\0';
			ok = parse_target(answer, target);
		}
	}
	if (!ok)
		esp_http_client_close(client);	/* start clean next time */
	return ok;
}

static esp_http_client_handle_t http_client_new(void)
{
	const esp_http_client_config_t config = {
		.host = CONFIG_SWARM_SERVER_IP,
		.port = CONFIG_SWARM_SERVER_PORT,
		.path = "/",
		.timeout_ms = HTTP_TIMEOUT_MS,
		.keep_alive_enable = true,
	};
	esp_http_client_handle_t client = esp_http_client_init(&config);
	configASSERT(client);
	return client;
}

/* Node side: put the state into the mesh, addressed to the server */
static void node_send_state(const robot_state_msg_t *state)
{
	robot_state_msg_t msg = *state;
	mesh_addr_t server = {
		.mip.ip4.addr = esp_ip4addr_aton(CONFIG_SWARM_SERVER_IP),
		.mip.port = CONFIG_SWARM_SERVER_PORT,
	};
	mesh_data_t data = {
		.data = (uint8_t *)&msg, .size = sizeof(msg),
		.proto = MESH_PROTO_BIN, .tos = MESH_TOS_P2P,
	};
	esp_err_t err = esp_mesh_send(&server, &data,
			MESH_DATA_TODS | MESH_DATA_NONBLOCK, NULL, 0);
	if (err != ESP_OK)
		ESP_LOGD(TAG, "mesh send: %s", esp_err_to_name(err));
}

/* Periodic report of this robot's own state */
static void report_task(void *arg)
{
	esp_http_client_handle_t client = http_client_new();
	uint8_t mac[6];
	TickType_t tick = xTaskGetTickCount();

	ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
	for (;;) {
		robot_state_msg_t state;
		stm32_link_get_state(&state);

		if (mesh_net_connected()) {
			if (!esp_mesh_is_root()) {
				node_send_state(&state);	/* answer: node_receive_task */
			} else if (mesh_net_has_ip()) {
				robot_target_msg_t target;
				if (http_exchange(client, mac, &state, &target))
					stm32_link_set_target(&target);
				else
					ESP_LOGD(TAG, "exchange failed");
			}
		}
		if (xTaskDelayUntil(&tick, pdMS_TO_TICKS(CONFIG_SWARM_SERVER_PERIOD_MS)) == pdFALSE)
			tick = xTaskGetTickCount();
	}
}

/* Node side: targets coming back from the root */
static void node_receive_task(void *arg)
{
	for (;;) {
		robot_target_msg_t target;
		mesh_addr_t from;
		mesh_data_t data = { .data = (uint8_t *)&target, .size = sizeof(target) };
		int flag = 0;

		esp_err_t err = esp_mesh_recv(&from, &data, RECV_TIMEOUT_MS, &flag, NULL, 0);
		if (err != ESP_OK) {
			vTaskDelay(pdMS_TO_TICKS(10));	/* e.g. mesh not started yet */
			continue;
		}
		if ((flag & MESH_DATA_FROMDS) && data.size == sizeof(target))
			stm32_link_set_target(&target);
	}
}

/* Root side: forward the requests of the other nodes to the server */
static void root_forward_task(void *arg)
{
	esp_http_client_handle_t client = http_client_new();

	for (;;) {
		robot_state_msg_t state;
		mesh_addr_t from, to;
		mesh_data_t data = { .data = (uint8_t *)&state, .size = sizeof(state) };
		int flag = 0;

		if (!esp_mesh_is_root() || !mesh_net_has_ip()) {
			vTaskDelay(pdMS_TO_TICKS(100));
			continue;
		}
		if (esp_mesh_recv_toDS(&from, &to, &data, RECV_TIMEOUT_MS, &flag, NULL, 0) != ESP_OK) {
			vTaskDelay(pdMS_TO_TICKS(10));
			continue;
		}
		if (data.size != sizeof(state))
			continue;

		/* the server address is the configured one, `to` is not used */
		robot_target_msg_t target;
		if (!http_exchange(client, from.addr, &state, &target))
			continue;
		mesh_data_t reply = {
			.data = (uint8_t *)&target, .size = sizeof(target),
			.proto = MESH_PROTO_BIN, .tos = MESH_TOS_P2P,
		};
		esp_err_t err = esp_mesh_send(&from, &reply,
				MESH_DATA_FROMDS | MESH_DATA_NONBLOCK, NULL, 0);
		if (err != ESP_OK)
			ESP_LOGD(TAG, "mesh reply: %s", esp_err_to_name(err));
	}
}

void server_task_start(unsigned priority)
{
	configASSERT(xTaskCreate(report_task, "report", 4096, NULL, priority, NULL) == pdPASS);
	configASSERT(xTaskCreate(node_receive_task, "mesh_rx", 3072, NULL, priority, NULL) == pdPASS);
	configASSERT(xTaskCreate(root_forward_task, "forward", 4096, NULL, priority, NULL) == pdPASS);
}
