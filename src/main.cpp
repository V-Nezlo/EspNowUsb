extern "C"
{
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_mac.h"
}

#include "tinyusb.h"
#include "tusb_cdc_acm.h"

#include <EspNowUSBProto/Parser.hpp>

#include <string>
#include <array>
#include <vector>
#include <cstring>
#include <cstdlib>
#include <cstdio>

static constexpr char TAG[] = "Bridge";
static constexpr uint8_t kMaxPeers = 20;
static esp_now_peer_info_t peers[kMaxPeers];
static int peer_count = 0;
static constexpr tinyusb_cdcacm_itf_t kItf = TINYUSB_CDC_ACM_0;

static EspNowBinaryParser parser;

static std::string macToString(const uint8_t *mac)
{
	char buf[18];
	snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
			 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
	return std::string(buf);
}

static bool add_peer_if_needed(const uint8_t *mac)
{
	for (int i = 0; i < peer_count; ++i) {
		if (memcmp(peers[i].peer_addr, mac, 6) == 0)
			return true;
	}
	if (peer_count >= kMaxPeers) {
		ESP_LOGW(TAG, "Peer list full");
		return false;
	}
	esp_now_peer_info_t peer = {};
	memcpy(peer.peer_addr, mac, 6);
	peer.channel = 0;
	peer.encrypt = false;

	if (esp_now_add_peer(&peer) == ESP_OK) {
		peers[peer_count++] = peer;
		ESP_LOGI(TAG, "Added peer %s", macToString(mac).c_str());
		return true;
	} else {
		ESP_LOGE(TAG, "esp_now_add_peer failed for %s", macToString(mac).c_str());
		return false;
	}
}

static void process_usb_data(const uint8_t *data, size_t len)
{
	size_t consumed = parser.update(data, len);

	if (parser.isReady()){
		std::array<uint8_t, 6> mac{};
		if (parser.getMac(mac)) {
			// Пинг, надо ответить тем же
			if (mac[0] == 0xff && mac[1] == 0xff && mac[2] == 0xff && mac[3] == 0xff && mac[4] == 0xff && mac[5] == 0xff) {
				uint8_t packet[264];
				ESP_LOGI(TAG, "USB: Ping message identified");
				size_t outLen = EspNowBinaryParser::assemblePacket(mac, data, len, packet, sizeof(packet));
				if (outLen > 0) {
					tinyusb_cdcacm_write_queue(kItf, packet, outLen);
					tinyusb_cdcacm_write_flush(kItf, 0);
				}
			} else {
				const uint8_t *payload = parser.payload();
				size_t payloadLen = parser.payloadSize();
				ESP_LOGI(TAG, "USB: Message Received, MAC: %s", macToString(mac.data()).c_str());

				if (add_peer_if_needed(mac.data())) {
					esp_err_t r = esp_now_send(mac.data(), payload, payloadLen);
					if (r != ESP_OK) {
						ESP_LOGW(TAG, "esp_now_send failed: %d", r);
					}
				}
			}
		}
		parser.reset();
	}

	if (consumed < len) {
		process_usb_data(data + consumed, len - consumed);
	}
}

// --------- USB callback ----------
static void usb_cdc_rx_callback(int itf, cdcacm_event_t *event)
{
	if (!event) {
		return;
	}

	if (event->type == CDC_EVENT_RX) {
		uint8_t buf[512];
		size_t len = 0;
		tinyusb_cdcacm_read((tinyusb_cdcacm_itf_t)itf, buf, sizeof(buf), &len);
		if (len > 0) {
			process_usb_data(buf, len);
		}
	}
}

// --------- ESP-NOW recv callback ----------
static void espnow_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int data_len)
{
	if (!info) {
		return;
	}

	ESP_LOGI("NOW", "Received data from %02X:%02X:%02X:%02X:%02X:%02X, len=%d",
			 info->src_addr[0], info->src_addr[1], info->src_addr[2],
			 info->src_addr[3], info->src_addr[4], info->src_addr[5],
			 data_len);

	const uint8_t *mac = info->src_addr;
	uint8_t packet[264];
	size_t outLen = EspNowBinaryParser::assemblePacket(
		*reinterpret_cast<const std::array<uint8_t, 6> *>(mac),
		data,
		data_len,
		packet,
		sizeof(packet));

	if (outLen > 0) {
		tinyusb_cdcacm_write_queue(kItf, packet, outLen);
		tinyusb_cdcacm_write_flush(kItf, 0);
	}
}

// --------- app_main ----------
extern "C" void app_main(void)
{
	ESP_ERROR_CHECK(nvs_flash_init());
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());

	wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&cfg));
	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
	ESP_ERROR_CHECK(esp_wifi_start());

	ESP_ERROR_CHECK(esp_now_init());
	esp_now_register_recv_cb(espnow_recv_cb);

	tinyusb_config_t tusb_cfg = {
		.task{
			.size = 4096,
			.priority = 5,
			.xCoreID = 0},

	}; 
	ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));

	tinyusb_config_cdcacm_t acm_cfg = {
		.cdc_port = TINYUSB_CDC_ACM_0,
		.callback_rx = usb_cdc_rx_callback,
	};

	ESP_ERROR_CHECK(tusb_cdc_acm_init(&acm_cfg));
	ESP_LOGI(TAG, "USB CDC <-> ESP-NOW binary bridge started");

	uint8_t mac[6];
	ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
	ESP_LOGI("MAC", "Wi-Fi STA MAC: %02X:%02X:%02X:%02X:%02X:%02X",
			 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

	while(true){
		vTaskDelay(1000 / portTICK_PERIOD_MS);
	}
}