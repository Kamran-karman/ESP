#include <stdio.h>
#include <string.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "mdns.h"

// Настройки Wi-Fi (замените на свои)
#define WIFI_SSID "Beeline_2G_FF8145"
#define WIFI_PASS "HsgSTqshJs"
#define UDP_PORT 12345

static const char *TAG = "ESP32_UDP_MDNS";

// Обработчик событий Wi-Fi
static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                               int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
        ESP_LOGI(TAG, "Retry connecting to AP");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
    }
}

// Инициализация Wi-Fi в режиме STA
static void wifi_init_sta(void) {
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
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
}

// Задача UDP-сервера
static void udp_server_task(void *pvParameters) {
    char rx_buffer[128];
    struct sockaddr_in dest_addr;
    dest_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(UDP_PORT);

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Failed to create socket: errno %d", errno);
        vTaskDelete(NULL);
    }

    int err = bind(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    if (err < 0) {
        ESP_LOGE(TAG, "Socket bind error: errno %d", errno);
        close(sock);
        vTaskDelete(NULL);
    }
    ESP_LOGI(TAG, "UDP server listening on port %d", UDP_PORT);

    while (1) {
        struct sockaddr_in source_addr;
        socklen_t addr_len = sizeof(source_addr);
        int len = recvfrom(sock, rx_buffer, sizeof(rx_buffer) - 1, 0,
                           (struct sockaddr *)&source_addr, &addr_len);
        if (len < 0) {
            ESP_LOGE(TAG, "recvfrom error: errno %d", errno);
            continue;
        }
        rx_buffer[len] = '\0';
        ESP_LOGI(TAG, "Received %d bytes from %s:%d", len,
                 inet_ntoa(source_addr.sin_addr), ntohs(source_addr.sin_port));
        ESP_LOG_BUFFER_HEX(TAG, rx_buffer, len);
        // В udp_server_task внутри while (1) после получения пакета (после вывода лога)
		if (rx_buffer[0] == 0xFF) {
		    // Отправляем ответ с байтом 0xFE и, возможно, дополнительной информацией
		    char response[4] = {0xFE, 0, 0, 0};  // Первый байт – маркер ответа
		    int send_len = sendto(sock, response, sizeof(response), 0,
		                          (struct sockaddr *)&source_addr, sizeof(source_addr));
		    if (send_len < 0) {
		        ESP_LOGE(TAG, "sendto error during discovery response: errno %d", errno);
		    } else {
		        ESP_LOGI(TAG, "Discovery response sent to %s", inet_ntoa(source_addr.sin_addr));
		    }
		    continue; // можно не отправлять обычное эхо, если нужно
		}
		// Остальной код (эхо первых двух байт) остаётся без изменений

        // Простой ответ: эхо первых двух байт
        char response[2] = {rx_buffer[0] - 1, rx_buffer[1] + rx_buffer[0]};
        int send_len = sendto(sock, response, sizeof(response), 0,
                              (struct sockaddr *)&source_addr, sizeof(source_addr));
        if (send_len < 0) {
            ESP_LOGE(TAG, "sendto error: errno %d", errno);
        } else {
            ESP_LOGI(TAG, "Response sent");
        }
    }

    close(sock);
    vTaskDelete(NULL);
}

void app_main(void) {
    // Инициализация NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Подключение к Wi-Fi
    wifi_init_sta();

    // Инициализация mDNS
    ESP_ERROR_CHECK(mdns_init());
    ESP_ERROR_CHECK(mdns_hostname_set("esp32-udp"));               // имя хоста (будет .local)
    ESP_ERROR_CHECK(mdns_instance_name_set("ESP32 UDP Server"));

    // Добавление сервиса типа "_myapp._udp.local."
    mdns_txt_item_t serviceTxtData[] = {
        {"version", "1.0"}
    };
    ESP_ERROR_CHECK(mdns_service_add("ESP32-UDP-Server", "_myapp", "_udp", UDP_PORT,
                                     serviceTxtData, sizeof(serviceTxtData)/sizeof(serviceTxtData[0])));

    ESP_LOGI(TAG, "mDNS service added");

    // Запуск UDP-сервера в отдельной задаче
    xTaskCreate(udp_server_task, "udp_server", 4096, NULL, 5, NULL);
}