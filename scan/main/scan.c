/* Scan Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

/*
    This example shows how to scan for available set of APs.
*/
#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_event.h"
#include "freertos/projdefs.h"
#include "nvs_flash.h"
#include "regex.h"

#define DEFAULT_SCAN_LIST_SIZE 10
#define SSID "Beeline_2G_FF8145"

#ifdef CONFIG_EXAMPLE_USE_SCAN_CHANNEL_BITMAP
#define USE_CHANNEL_BITMAP 1
#define CHANNEL_LIST_SIZE 3
static uint8_t channel_list[CHANNEL_LIST_SIZE] = {1, 6, 11};
#endif /*CONFIG_EXAMPLE_USE_SCAN_CHANNEL_BITMAP*/

static const char *TAG = "scan";

#ifdef USE_CHANNEL_BITMAP
static void array_2_channel_bitmap(const uint8_t channel_list[], const uint8_t channel_list_size, wifi_scan_config_t *scan_config) {

    for(uint8_t i = 0; i < channel_list_size; i++) {
        uint8_t channel = channel_list[i];
        scan_config->channel_bitmap.ghz_2_channels |= (1 << channel);
    }
}
#endif /*USE_CHANNEL_BITMAP*/


/* Initialize Wi-Fi as sta and set scan method */

void app_main(void)
{
    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK( ret );
    
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();
    assert(sta_netif);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    uint16_t number = DEFAULT_SCAN_LIST_SIZE;


    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    
    uint8_t last_rssi = 0;
	wifi_ap_record_t ap_info[DEFAULT_SCAN_LIST_SIZE];
	memset(ap_info, 0, sizeof(ap_info));

    while (1) {
    	esp_wifi_scan_start(NULL, true);
		ESP_ERROR_CHECK(esp_wifi_scan_get_ap_records(&number, ap_info));
		int wifi_num = 0;
		for(int i = 0; i < number; i++) {
			if (strcmp((const char*)ap_info[i].ssid, SSID) == 0) {
				wifi_num = i;
				break;
			}			
		}
		uint8_t cur_rssi = ap_info[wifi_num].rssi;
		if (cur_rssi > last_rssi) {
			ESP_LOGI(TAG, "OK, %d", ap_info[wifi_num].rssi);
			last_rssi = cur_rssi;
		}
		else if (cur_rssi < last_rssi) {
			ESP_LOGE(TAG, "STOP, %d", ap_info[wifi_num].rssi);		
			last_rssi = cur_rssi;
		}
		else {
			ESP_LOGW(TAG, "GO, %d", ap_info[wifi_num].rssi);
		}
		vTaskDelay(pdMS_TO_TICKS(2000));
	}
}
