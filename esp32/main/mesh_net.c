/**
 * @file    : mesh_net.c
 * @brief   : ESP-WIFI-MESH bring up. The root is elected by the mesh and is
 * the only node running an IP stack towards the router.
 */

#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_mesh.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "mesh_net.h"

static const char *TAG = "mesh_net";
static const uint8_t MESH_ID[6] = { 'S', 'W', 'A', 'R', 'M', '1' };

static esp_netif_t *s_netif_sta;
static volatile bool s_connected, s_has_ip;

bool mesh_net_connected(void)
{
	return s_connected;
}

bool mesh_net_has_ip(void)
{
	return s_has_ip;
}

static void on_mesh_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	switch (id) {
	case MESH_EVENT_PARENT_CONNECTED:
		s_connected = true;
		ESP_LOGI(TAG, "connected, %s", esp_mesh_is_root() ? "root" : "node");
		if (esp_mesh_is_root()) {
			esp_netif_dhcpc_stop(s_netif_sta);
			esp_netif_dhcpc_start(s_netif_sta);
		}
		break;
	case MESH_EVENT_PARENT_DISCONNECTED:
		s_connected = false;
		s_has_ip = false;
		ESP_LOGW(TAG, "disconnected");
		break;
	default:
		break;
	}
}

static void on_got_ip(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	const ip_event_got_ip_t *event = data;

	ESP_LOGI(TAG, "ip " IPSTR, IP2STR(&event->ip_info.ip));
	s_has_ip = true;
	/* let the other nodes send data to the outside network */
	esp_mesh_post_toDS_state(true);
}

void mesh_net_start(void)
{
	esp_err_t err = nvs_flash_init();
	if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		ESP_ERROR_CHECK(nvs_flash_erase());
		err = nvs_flash_init();
	}
	ESP_ERROR_CHECK(err);

	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());
	ESP_ERROR_CHECK(esp_netif_create_default_wifi_mesh_netifs(&s_netif_sta, NULL));

	wifi_init_config_t wifi = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&wifi));
	ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_got_ip, NULL));
	ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
	ESP_ERROR_CHECK(esp_wifi_start());

	ESP_ERROR_CHECK(esp_mesh_init());
	ESP_ERROR_CHECK(esp_event_handler_register(MESH_EVENT, ESP_EVENT_ANY_ID, on_mesh_event, NULL));
	ESP_ERROR_CHECK(esp_mesh_set_max_layer(CONFIG_SWARM_MESH_MAX_LAYER));
	/* no modem sleep: latency matters more than battery here */
	ESP_ERROR_CHECK(esp_mesh_disable_ps());

	mesh_cfg_t cfg = MESH_INIT_CONFIG_DEFAULT();
	memcpy(cfg.mesh_id.addr, MESH_ID, sizeof(MESH_ID));
	cfg.channel = CONFIG_SWARM_WIFI_CHANNEL;
	cfg.allow_channel_switch = true;
	cfg.router.ssid_len = strlen(CONFIG_SWARM_ROUTER_SSID);
	memcpy(cfg.router.ssid, CONFIG_SWARM_ROUTER_SSID, cfg.router.ssid_len);
	strlcpy((char *)cfg.router.password, CONFIG_SWARM_ROUTER_PASSWORD,
			sizeof(cfg.router.password));
	cfg.mesh_ap.max_connection = 6;
	strlcpy((char *)cfg.mesh_ap.password, CONFIG_SWARM_MESH_PASSWORD,
			sizeof(cfg.mesh_ap.password));
	ESP_ERROR_CHECK(esp_mesh_set_ap_authmode(WIFI_AUTH_WPA2_PSK));
	ESP_ERROR_CHECK(esp_mesh_set_config(&cfg));
	ESP_ERROR_CHECK(esp_mesh_start());
}
