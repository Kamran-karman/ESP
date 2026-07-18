#include <stdint.h>
#include <string.h>
#include "esp_err.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#define MAX_RETRY 5

static int s_retry_num = 0;
static uint32_t s_phone_ip = 0;


#define ESP_WIFI_SSID "Амилии"
#define ESP_WIFI_PASS "kamran26"
#define PORT_NUMBER 12345 // Установленный порт для UDP
#define PHONE_PORT 12345  // Порт телефона для передачи данных
//#define PHONE_IP "100.107.121.9" // IP-адрес телефона
#ifdef CONFIG_EXAMPLE_USE_SCAN_CHANNEL_BITMAP
#define USE_CHANNEL_BITMAP 1
#define CHANNEL_LIST_SIZE 3
static uint8_t channel_list[CHANNEL_LIST_SIZE] = {1, 6, 11};
#endif /*CONFIG_EXAMPLE_USE_SCAN_CHANNEL_BITMAP*/

const char* TAG = "Android";

#ifdef USE_CHANNEL_BITMAP
static void array_2_channel_bitmap(const uint8_t channel_list[], const uint8_t channel_list_size, wifi_scan_config_t *scan_config) {

    for(uint8_t i = 0; i < channel_list_size; i++) {
        uint8_t channel = channel_list[i];
        scan_config->channel_bitmap.ghz_2_channels |= (1 << channel);
    }
}
#endif /*USE_CHANNEL_BITMAP*/

static void send_data_to_phone(const char, const char*, int);

static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                               int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < MAX_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "Retry connecting to AP");
        } else {
            ESP_LOGE(TAG, "Failed to connect to AP");
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "Phone IP (gateway): " IPSTR, IP2STR(&event->ip_info.gw));
        s_phone_ip = event->ip_info.gw.addr; // Сохраняем адрес телефона
        s_retry_num = 0;
        
        struct in_addr phone_addr;
	    phone_addr.s_addr = s_phone_ip;
	    send_data_to_phone(0xFF, inet_ntoa(phone_addr), PHONE_PORT);
    }
}

static void send_data_to_phone(const char comand, const char* phone_ip, int phone_port) {
    struct sockaddr_in dest_addr;
    int addr_family = AF_INET;
    int ip_protocol = IPPROTO_UDP;

    // Создаём UDP-сокет
    int sock = socket(addr_family, SOCK_DGRAM, ip_protocol);
    if (sock < 0) {
        ESP_LOGE(TAG, "Failed to create socket for sending: errno %d", errno);
        return;
    }
    ESP_LOGI(TAG, "UDP socket created for sending");

    dest_addr.sin_addr.s_addr = inet_addr(phone_ip); // IP-адрес телефона
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(phone_port);
    
    char message[128] = {[0] = comand};

    // Отправка данных
    int err = sendto(sock, message, strlen(message), 0, (struct sockaddr*)&dest_addr, sizeof(dest_addr));
    if (err < 0) {
        ESP_LOGE(TAG, "Error occurred during sending: errno %d", errno);
    } else {
        ESP_LOGI(TAG, "Message sent to %s:%d -> %s", phone_ip, phone_port, message);
    }

    // Закрытие сокета (освобождаем ресурсы)
    close(sock);
}

static void udp_server_task(void *pvParameters) {
    char rx_buffer[128]; // Буфер для входящих данных
    char addr_str[128];
    int addr_family = AF_INET;
    int ip_protocol = IPPROTO_UDP;
    struct sockaddr_in destAddr;

    destAddr.sin_addr.s_addr = htonl(INADDR_ANY);
    destAddr.sin_family = AF_INET;
    destAddr.sin_port = htons(PORT_NUMBER);
    int sock = socket(addr_family, SOCK_DGRAM, ip_protocol);
    if (sock < 0) {
        ESP_LOGE(TAG, "Failed to create socket: errno %d", errno);
        vTaskDelete(NULL);
    }
    ESP_LOGI(TAG, "A socket for UDP connection has been created.");

    int err = bind(sock, (struct sockaddr *)&destAddr, sizeof(destAddr));
    if (err < 0) {
        ESP_LOGE(TAG, "Socket bind error: errno %d", errno);
        close(sock);
        vTaskDelete(NULL);
    }
    ESP_LOGI(TAG, "The socket is connected; the port: %d", PORT_NUMBER);

    // Add this inside your while (1) loop in udp_server_task
	while (1) {
	    //ESP_LOGI(TAG, "Heartbeat: Waiting for UDP data...");
	    struct sockaddr_in sourceAddr;
	    socklen_t socklen = sizeof(sourceAddr);
	    int len = recvfrom(sock, rx_buffer, sizeof(rx_buffer) - 1, MSG_DONTWAIT, (struct sockaddr *)&sourceAddr, &socklen);
	
	    if (len < 0) { // recvfrom returns -1, meaning no packet was received yet
	        if (errno != EWOULDBLOCK) {
	            ESP_LOGE(TAG, "Error on recvfrom: errno %d", errno);
	        }
	    } else {
	        //rx_buffer[len] = '\0';
	        inet_ntoa_r(sourceAddr.sin_addr, addr_str, sizeof(addr_str) - 1);
	        ESP_LOGI(TAG, "Received message from %s: %d, %d", addr_str, rx_buffer[0], rx_buffer[1]);
	
	        /*uint8_t received_byte = (uint8_t)atoi(rx_buffer);
	        ESP_LOGI(TAG, "Transformed number: %d", received_byte);*/
	        if (rx_buffer[0] % 6 == 0 && s_phone_ip != 0) {
			    struct in_addr phone_addr;
			    phone_addr.s_addr = s_phone_ip;
			    send_data_to_phone(66, inet_ntoa(phone_addr), PHONE_PORT);
			}
    }

    vTaskDelay(pdMS_TO_TICKS(500));
}
    close(sock);
    vTaskDelete(NULL);
}

void app_main(void)
{
	esp_err_t ret = nvs_flash_init();
	if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
	    ESP_ERROR_CHECK(nvs_flash_erase());
	    ret = nvs_flash_init();
	}
	ESP_ERROR_CHECK(ret);
	
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());
	esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();
	assert(sta_netif);
	
	wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&cfg));
	
	ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
	ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));
	
	wifi_config_t wifi_config = {
	    .sta = {
	        .ssid = ESP_WIFI_SSID,
	        .password = ESP_WIFI_PASS,
	        .threshold.authmode = WIFI_AUTH_OPEN, // или нужный режим
	    },
	};
	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
	ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
	ESP_ERROR_CHECK(esp_wifi_start());
    
    esp_netif_ip_info_t ip_info;
    esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (netif && esp_netif_get_ip_info(netif, &ip_info) == ESP_OK) {
        ESP_LOGI(TAG, "Connected! IP ESP32: " IPSTR, IP2STR(&ip_info.ip));
        ESP_LOGI(TAG, "Waiting for commands on UDP port %d...", PORT_NUMBER);
    } else {
        ESP_LOGE(TAG, "Error obtaining IP address!");
    }

    // Запускаем задачу для обработки UDP
    xTaskCreate(udp_server_task, "udp_server_task", 4096, NULL, 5, NULL);
}
