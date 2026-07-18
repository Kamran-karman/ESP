#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/_types.h>
#include "esp_err.h"
#include "esp_wifi_types_generic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_bt.h"
//#include "nvs.h"
#include "nvs_flash.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_main.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "mdns.h"
#include "vfs_fat_internal.h"

#define BUFEER_SIZE 64	
#define VERSION "0"
#define NEXT if (next_state) { next_state = false; break;}
#define ANSWER_ERR 111

const char* TAG = "DronYarakatan";

enum StateConnection {BLE, WIFI, HOTSPOT, ERR_CON};
enum StateConnection state_con = BLE;
const char* stateConName = {"BLE", "WIFI", "HOTSPOT", "ERR_CON"}; 
enum Sposobs {NA_LETU, VNUTRI, U_OKNA, NA_ULICE, ERR_SPOSOB};
enum Sposobs sposobs;
const char* sposobsName = {"NA_LETU", "VNUTRI", "U_OKNA", "NA_ULICE", "ERR_SPOSOB"}; 

static uint8_t rx_buffer[BUFEER_SIZE];
static uint8_t tx_buffer[BUFEER_SIZE];

static bool begin_set = false;
static bool next_state = false;
static bool first = false;
static bool zakaz = false;
static bool go_back = false;

// ================= BLE ====================
static const char *DEVICE_NAME = "Yarkatan";

// UUID сервиса и характеристик
#define SERVICE_UUID        0xABCD
#define CHAR_RX_UUID        0x1234  // Для приема команд от клиента
#define CHAR_TX_UUID        0x1235  // Для отправки ответов клиенту

// Структура для управления BLE
static struct {
    uint16_t gatts_if;
    uint16_t app_id;
    uint16_t conn_id;
    uint16_t service_handle;
    esp_gatt_srvc_id_t service_id;
    uint16_t char_rx_handle;
    esp_bt_uuid_t char_rx_uuid;
    uint16_t char_tx_handle;
    esp_bt_uuid_t char_tx_uuid;
    bool is_connected;
} ble_control;

// Буферы для данных
static size_t ble_rx_buffer_len = 0;
static size_t ble_tx_buffer_len = 0;

static esp_ble_adv_params_t adv_params;
static bool adv_data_set_complete = false;
static bool scan_rsp_data_set_complete = false;


// ================ UDP ===================
#define UDP_PORT 12345

// ========== Wi-Fi ============
#define MDNS_HOSTNAME "esp32-udp"
#define MDNS_SEVICE_NAME "ESP32-UDP-Server"

static char wifi_ssid[32] = "Beeline_2G_FF8145";
static char wifi_pass[64] = "HsgSTqshJs";

// ========== Hotspot =============
static char hotspot_ssid[32] = "Амилии";
static char hotspot_pass[64] = "kamran26";

static int s_retry_num = 0;
static uint32_t s_phone_ip = 0;

// Прототипы функций
static void switch_state(void);
static uint8_t choose_answer(void);

// BLE
static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param);
static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param);
static void ble_init(void);
static void ble_deinit(void);
static void ble_create_service(void);
static void ble_start_advertising(void);
static void ble_task(void *pvParameters);
static void process_received_data(void);

// UDP
static void udp_server_task(void *pvParameters);
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data);
static void wifi_init_sta(void);
static void wifi_deinit(void);
static void send_data(int sock, const uint8_t* data, size_t len, struct sockaddr_in dest_addr);

// WiFi

// Hotspot


// === UDP ===
static void udp_server_task(void *pvParameters) {
	wifi_init_sta();
	
	if (state_con == HOTSPOT) {
		// Инициализация mDNS
		ESP_ERROR_CHECK(mdns_init());
		ESP_ERROR_CHECK(mdns_hostname_set(MDNS_HOSTNAME));
		ESP_ERROR_CHECK(mdns_instance_name_set("ESP32 UDP Server"));
		mdns_txt_item_t serviceTxData[] = {
			{"version", VERSION},
		};
		ESP_ERROR_CHECK(mdns_service_add(MDNS_SEVICE_NAME, "_myapp", "_udp", UDP_PORT,
						serviceTxData, sizeof(serviceTxData)/sizeof(serviceTxData[0])));
		ESP_LOGI(TAG, "mDNS service added");
	}
	
	char addr_str[128];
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
    ESP_LOGI(TAG, "The socket is connected; the port: %d", UDP_PORT);

    
    while (1) {
		struct sockaddr_in source_addr;
        socklen_t addr_len = sizeof(source_addr);
        int len = recvfrom(sock, rx_buffer, sizeof(rx_buffer) - 1, 0,
                           (struct sockaddr *)&source_addr, &addr_len);
		
		if (len < 0) {
			if (errno != EWOULDBLOCK) {
	            ESP_LOGE(TAG, "Error on recvfrom: errno %d", errno);
			} 
			else {
				ESP_LOGW(TAG, "E would block (%d)", errno);
			}
			continue;
		}
		
		inet_ntoa_r(source_addr.sin_addr, addr_str, sizeof(addr_str) - 1);
		ESP_LOGI(TAG, "Received message (%d, %d) from %s:%d", rx_buffer[0], rx_buffer[1], addr_str, ntohs(source_addr.sin_port));
		
		uint8_t answer = choose_answer();
		
		if (state_con == HOTSPOT) {
			if (rx_buffer[0] == 0xFF) {
		        const uint8_t response[4] = {answer, 0, 0, 0};
		        send_data(sock, response, sizeof(response), source_addr);
		        continue;
		    }
			
			if (s_phone_ip != 0) {
			    source_addr.sin_addr.s_addr = s_phone_ip;
			    const uint8_t coms[2] = {answer, 0};
			    ESP_LOGI(TAG, "Send data to %s", inet_ntoa(source_addr.sin_addr));
			    send_data(sock, coms, sizeof(coms), source_addr);
			}
		}
		else if (state_con == WIFI) {
			if (rx_buffer[0] == 0xFF) {
				const uint8_t response[4] = {answer, 0, 0, 0};  // Первый байт – маркер ответа
              	send_data(sock, response, sizeof(response), source_addr);
			    continue;
			}
			
			const uint8_t response[2] = {answer, 0};
	        send_data(sock, response, sizeof(response), source_addr);
		}
		if (!zakaz) { 
			next_state = true;
			state_con = BLE;
			go_back = true;
		}
		
		NEXT
		vTaskDelay(pdMS_TO_TICKS(100));
	}
	wifi_deinit();
	close(sock);
	switch_state();
    vTaskDelete(NULL);
}

static void send_data(int sock, const uint8_t* data, size_t len, struct sockaddr_in dest_addr) {
    int err = sendto(sock, data, len, 0, (struct sockaddr*)&dest_addr, sizeof(dest_addr));
    if (err < 0) {
        ESP_LOGE(TAG, "Error sending data: errno %d", errno);
    } else {
        char ip_str[16];
        inet_ntoa_r(dest_addr.sin_addr, ip_str, sizeof(ip_str) - 1);
        ESP_LOGI(TAG, "Sent %d bytes to %s:%d", len, ip_str, ntohs(dest_addr.sin_port));
        ESP_LOG_BUFFER_HEX(TAG, data, len);
    }
}

static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
	if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
        ESP_LOGI(TAG, "Retry connecting to AP");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
		if (state_con == WIFI) {
			ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        	ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
		}
		else if (state_con == HOTSPOT) {
			ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
	        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
	        ESP_LOGI(TAG, "Phone IP (gateway): " IPSTR, IP2STR(&event->ip_info.gw));
	        s_phone_ip = event->ip_info.gw.addr; // Сохраняем адрес телефона
	        s_retry_num = 0;
	        
	        struct in_addr phone_addr;
		    phone_addr.s_addr = s_phone_ip;
		    struct sockaddr_in dest_addr;
		    dest_addr.sin_addr.s_addr = s_phone_ip;
		    dest_addr.sin_family = AF_INET;
		    dest_addr.sin_port = htons(UDP_PORT);
		    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
		    if (sock < 0) {
		        ESP_LOGE(TAG, "Failed to create socket for sending: errno %d", errno);
		        return;
		    }
		    //const uint8_t a = 0xFF;
		    //send_data(sock, &a, sizeof(a), dest_addr);
		}
	}
}

static void wifi_init_sta(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();
    assert(sta_netif);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));
	
	wifi_config_t wifi_cfg;
	memset(&wifi_cfg, 0, sizeof(wifi_cfg));
	
	if (state_con == WIFI) {
		strlcpy((char*)wifi_cfg.sta.ssid, wifi_ssid, sizeof(wifi_cfg.sta.ssid));
		strlcpy((char*)wifi_cfg.sta.password, wifi_pass, sizeof(wifi_cfg.sta.password));
	}
	else {
		strlcpy((char*)wifi_cfg.sta.ssid, hotspot_ssid, sizeof(wifi_cfg.sta.ssid));
		strlcpy((char*)wifi_cfg.sta.password, hotspot_pass, sizeof(wifi_cfg.sta.password));
	}
	
	wifi_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
	
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
}

static void wifi_deinit(void) {
    // Остановка Wi-Fi
    esp_wifi_stop();
    esp_wifi_deinit();
    
    // Очистка обработчиков событий
    esp_event_handler_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler);
    esp_event_handler_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler);
    
    ESP_LOGI(TAG, "Wi-Fi deinitialized");
}

// === BLE ===
static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
        case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
            ESP_LOGI(TAG, "Advertising data set complete");
            adv_data_set_complete = true;
            if (adv_data_set_complete && scan_rsp_data_set_complete) {
                esp_ble_gap_start_advertising(&adv_params);
            }
            break;
            
        case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT:
            ESP_LOGI(TAG, "Scan response data set complete");
            scan_rsp_data_set_complete = true;
            if (adv_data_set_complete && scan_rsp_data_set_complete) {
                esp_ble_gap_start_advertising(&adv_params);
            }
            break;
            
        case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
            if (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
                ESP_LOGI(TAG, "Advertising started successfully");
            } else {
                ESP_LOGE(TAG, "Failed to start advertising");
                // Сбросить флаги для повторной попытки
                adv_data_set_complete = false;
                scan_rsp_data_set_complete = false;
            }
            break;
            
        case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
            ESP_LOGI(TAG, "Advertising stopped");
            break;
            
        default:
        	ESP_LOGW(TAG, "Default GAP");
            break;
    }
}


static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param) {
    // Все события должны проходить через этот обработчик
    switch (event) {
        case ESP_GATTS_REG_EVT:
            ESP_LOGI(TAG, "GATTS registered, app_id=%d, gatts_if=%d", 
                    param->reg.app_id, gatts_if);
            ble_control.gatts_if = gatts_if;
            ble_control.app_id = param->reg.app_id;
            
            // Создаем сервис
            esp_err_t ret = esp_ble_gatts_create_service(
                gatts_if,
                &ble_control.service_id,
                10
            );
            
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Failed to create service: %s", esp_err_to_name(ret));
            }
            break;
            
        case ESP_GATTS_CREATE_EVT:
            ESP_LOGI(TAG, "Service created, handle=%d", param->create.service_handle);
            ble_control.service_handle = param->create.service_handle;
            
            // Запускаем сервис
            esp_ble_gatts_start_service(ble_control.service_handle);
            
            // Добавляем характеристику для приема данных (RX)
            esp_ble_gatts_add_char(
                ble_control.service_handle,
                &ble_control.char_rx_uuid,
                ESP_GATT_PERM_WRITE,
                ESP_GATT_CHAR_PROP_BIT_WRITE,
                NULL,
                NULL
            );
            break;
            
        case ESP_GATTS_ADD_INCL_SRVC_EVT:
            ESP_LOGI(TAG, "Include service added");
            break;
            
        case ESP_GATTS_ADD_CHAR_EVT:
            ESP_LOGI(TAG, "Characteristic added, handle=%d, uuid=0x%04x", 
                    param->add_char.attr_handle, 
                    param->add_char.char_uuid.uuid.uuid16);
            
            // Сохраняем handle характеристик
            if (param->add_char.char_uuid.uuid.uuid16 == CHAR_RX_UUID) {
                ble_control.char_rx_handle = param->add_char.attr_handle;
                ESP_LOGI(TAG, "RX characteristic handle: %d", ble_control.char_rx_handle);
                
                // После добавления RX, добавляем TX
                esp_ble_gatts_add_char(
                    ble_control.service_handle,
                    &ble_control.char_tx_uuid,
                    ESP_GATT_PERM_READ,
                    ESP_GATT_CHAR_PROP_BIT_READ,
                    NULL,
                    NULL
                );
            } else if (param->add_char.char_uuid.uuid.uuid16 == CHAR_TX_UUID) {
                ble_control.char_tx_handle = param->add_char.attr_handle;
                ESP_LOGI(TAG, "TX characteristic handle: %d", ble_control.char_tx_handle);
                
                // Теперь все характеристики добавлены, можно запускать рекламу
                // Даем небольшое время для завершения операций
                vTaskDelay(pdMS_TO_TICKS(100));
                ble_start_advertising();
            }
            break;
            
        case ESP_GATTS_START_EVT:
            ESP_LOGI(TAG, "Service started");
            break;
            
        case ESP_GATTS_CONNECT_EVT:
            ESP_LOGI(TAG, "Device connected, conn_id=%d", param->connect.conn_id);
            ble_control.conn_id = param->connect.conn_id;
            ble_control.is_connected = true;
            esp_ble_gap_stop_advertising();
            break;
            
        case ESP_GATTS_DISCONNECT_EVT:
		    ESP_LOGI(TAG, "Device disconnected");
		    if (go_back) ESP_LOGI(TAG, "TRUE");
		    else ESP_LOGE(TAG, "FALSE");
		    ble_control.is_connected = false;
		    
		    // Очищаем буферы при разрыве соединения
		    ble_rx_buffer_len = 0;
		    ble_tx_buffer_len = 0;
		    memset(rx_buffer, 0, sizeof(rx_buffer));
		    memset(tx_buffer, 0, sizeof(tx_buffer));
		    
		    // Даем время перед перезапуском рекламы
		    vTaskDelay(pdMS_TO_TICKS(100));
		    ble_start_advertising();
		    break;
            
        case ESP_GATTS_READ_EVT:
		    ESP_LOGI(TAG, "Read event, handle=%d", param->read.handle);
		    if (param->read.handle == ble_control.char_tx_handle) {
		        ESP_LOGI(TAG, "Client reading from TX characteristic");
		        
		        // Простой ответ
		        esp_gatt_rsp_t rsp;
		        memset(&rsp, 0, sizeof(esp_gatt_rsp_t));
		        rsp.attr_value.handle = ble_control.char_tx_handle;
		        rsp.attr_value.len = 2;
		        //uint8_t answer = choose_answer();
		        rsp.attr_value.value[0] = tx_buffer[0];
		        //ESP_LOGI(TAG, "Answer %d", answer);
		        
		        esp_ble_gatts_send_response(gatts_if, 
		                                   param->read.conn_id, 
		                                   param->read.trans_id, 
		                                   ESP_GATT_OK, 
		                                   &rsp);
		    }
		    break;
            
    		// Добавьте в gatts_event_handler:
		case ESP_GATTS_EXEC_WRITE_EVT:
		    ESP_LOGI(TAG, "Execute write event, exec_write_flag=%d", param->exec_write.exec_write_flag);
		    if (param->exec_write.exec_write_flag == ESP_GATT_PREP_WRITE_EXEC) {
		        // Клиент подтвердил запись
		        esp_ble_gatts_send_response(
		            gatts_if,
		            param->exec_write.conn_id,
		            param->exec_write.trans_id,
		            ESP_GATT_OK,
		            NULL
		        );
		        
		        // Теперь можно обработать данные
		        if (ble_rx_buffer_len > 0) {
		            process_received_data();
		            ble_rx_buffer_len = 0;  // Очищаем буфер после обработки
		        }
		    }
		    break;
			
		case ESP_GATTS_WRITE_EVT:
		    if (param->write.handle == ble_control.char_rx_handle) {
		        ESP_LOGI(TAG, "Write event, is_prep=%d, len=%d", 
		                param->write.is_prep, param->write.len);
		        
		        if (!param->write.is_prep) {
		            // Немедленная запись (без подтверждения)
		            ble_rx_buffer_len = param->write.len;
		            if (ble_rx_buffer_len > sizeof(rx_buffer)) {
		                ble_rx_buffer_len = sizeof(rx_buffer);
		            }
		            
		            memcpy(rx_buffer, param->write.value, ble_rx_buffer_len);
		            ESP_LOGI(TAG, "Received %d bytes", ble_rx_buffer_len);
		            ESP_LOG_BUFFER_HEX(TAG, rx_buffer, ble_rx_buffer_len);
		            
		            // Обрабатываем сразу
		            process_received_data();
		            
		            esp_ble_gatts_send_response(
		                gatts_if,
		                param->write.conn_id,
		                param->write.trans_id,
		                ESP_GATT_OK,
		                NULL
		            );
		        } else {
		            // Подготовительная запись - сохраняем данные, но не обрабатываем
		            ble_rx_buffer_len = param->write.len;
		            if (ble_rx_buffer_len > sizeof(rx_buffer)) {
		                ble_rx_buffer_len = sizeof(rx_buffer);
		            }
		            
		            memcpy(rx_buffer, param->write.value, ble_rx_buffer_len);
		            ESP_LOGI(TAG, "Prepared write, %d bytes", ble_rx_buffer_len);
		            
		            // Отправляем ответ, что данные приняты
		            esp_ble_gatts_send_response(
		                gatts_if,
		                param->write.conn_id,
		                param->write.trans_id,
		                ESP_GATT_OK,
		                NULL
		            );
		        }
		    }
		    break;
            
        case ESP_GATTS_MTU_EVT:
            ESP_LOGI(TAG, "MTU updated: %d", param->mtu.mtu);
            break;
            
        default:
            ESP_LOGD(TAG, "Unhandled GATTS event: %d", event);
            break;
    }
}

static void ble_init(void) {
    ESP_LOGI(TAG, "Initializing BLE");
    
    // Инициализация контроллера BLE
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    esp_err_t ret = esp_bt_controller_init(&bt_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize controller: %s", esp_err_to_name(ret));
        return;
    }
    
    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable controller: %s", esp_err_to_name(ret));
        return;
    }
    
    // Инициализация Bluedroid
    ret = esp_bluedroid_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize bluedroid: %s", esp_err_to_name(ret));
        return;
    }
    
    ret = esp_bluedroid_enable();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable bluedroid: %s", esp_err_to_name(ret));
        return;
    }
    
    // Регистрация callback-функций
    ret = esp_ble_gatts_register_callback(gatts_event_handler);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register GATTS callback: %s", esp_err_to_name(ret));
        return;
    }
    
    ret = esp_ble_gap_register_callback(gap_event_handler);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register GAP callback: %s", esp_err_to_name(ret));
        return;
    }

	ret = esp_ble_gap_set_device_name(DEVICE_NAME);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Failed to device name callback: %s", esp_err_to_name(ret));
        return;
	}
}

// Создание сервиса BLE
static void ble_create_service(void) {
    ESP_LOGI(TAG, "Creating BLE service");
    
    // Определение UUID сервиса
    ble_control.service_id.id.inst_id = 0x00;
    ble_control.service_id.id.uuid.len = ESP_UUID_LEN_16;
    ble_control.service_id.id.uuid.uuid.uuid16 = SERVICE_UUID;
    ble_control.service_id.is_primary = true;
    
    // UUID характеристики для приема данных (RX)
    ble_control.char_rx_uuid.len = ESP_UUID_LEN_16;
    ble_control.char_rx_uuid.uuid.uuid16 = CHAR_RX_UUID;
    
    // UUID характеристики для отправки данных (TX)
    ble_control.char_tx_uuid.len = ESP_UUID_LEN_16;
    ble_control.char_tx_uuid.uuid.uuid16 = CHAR_TX_UUID;
    
    // Регистрация приложения
    esp_err_t ret = esp_ble_gatts_app_register(0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register app: %s", esp_err_to_name(ret));
        return;
    }
}

// Запуск рекламы
// Замените ble_start_advertising:
static void ble_start_advertising(void) {
    ESP_LOGI(TAG, "Starting advertising");
    
    // Простая конфигурация
    esp_ble_adv_params_t adv_params = {
        .adv_int_min = 0x20,
        .adv_int_max = 0x40,
        .adv_type = ADV_TYPE_IND,
        .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
        .channel_map = ADV_CHNL_ALL,
        .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
    };
    
    // Установка флагов
    uint8_t adv_data[31];
    uint8_t adv_data_len = 0;
    
    // Флаги
    adv_data[adv_data_len++] = 0x02; // Length
    adv_data[adv_data_len++] = 0x01; // AD Type: Flags
    adv_data[adv_data_len++] = 0x06; // Flags: LE General Discoverable | BR/EDR Not Supported
    
    // Полное имя устройства
    size_t name_len = strlen(DEVICE_NAME);
    adv_data[adv_data_len++] = name_len + 1;
    adv_data[adv_data_len++] = 0x09; // AD Type: Complete Local Name
    memcpy(&adv_data[adv_data_len], DEVICE_NAME, name_len);
    adv_data_len += name_len;
    
    // UUID сервиса
    adv_data[adv_data_len++] = 0x03; // Length
    adv_data[adv_data_len++] = 0x03; // AD Type: Complete List of 16-bit Service UUIDs
    adv_data[adv_data_len++] = (uint8_t)(SERVICE_UUID & 0xFF);
    adv_data[adv_data_len++] = (uint8_t)(SERVICE_UUID >> 8);
    
    ESP_LOGI(TAG, "Setting adv data, len=%d", adv_data_len);
    ESP_LOG_BUFFER_HEX(TAG, adv_data, adv_data_len);
    
    // Устанавливаем данные рекламы
    esp_err_t ret = esp_ble_gap_config_adv_data_raw(adv_data, adv_data_len);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set adv data: %s", esp_err_to_name(ret));
        return;
    }
    
    // Запускаем рекламу через небольшую задержку
    vTaskDelay(pdMS_TO_TICKS(100));
    
    ret = esp_ble_gap_start_advertising(&adv_params);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start advertising: %s", esp_err_to_name(ret));
    } else {
        ESP_LOGI(TAG, "Advertising started");
    }
}

static void ble_deinit(void) {
    // Остановка рекламы
    esp_ble_gap_stop_advertising();
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Отключение Bluedroid
    esp_bluedroid_disable();
    esp_bluedroid_deinit();
    
    // Отключение контроллера BLE
    esp_bt_controller_disable();
    esp_bt_controller_deinit();
    
    ESP_LOGI(TAG, "BLE deinitialized");
}

// Обработка полученных данных
static void process_received_data(void) {
    if (ble_rx_buffer_len == 0) {
        return;
    }
    
    // Пример обработки команд
    if (begin_set) {
		size_t len = ble_rx_buffer_len - 1;
		switch (rx_buffer[0]) {
			case 47:
				state_con = rx_buffer[1];
				ESP_LOGI(TAG, "State: %d", state_con);
				break;
			case 48:
				sposobs = rx_buffer[1];
				ESP_LOGI(TAG, "Sposobs: %d", sposobs);
				break;
			case 49:
				//size_t len = ble_rx_buffer_len - 1;
                if (len >= sizeof(wifi_ssid)) len = sizeof(wifi_ssid) - 1;
                memcpy(wifi_ssid, rx_buffer + 1, len);
                wifi_ssid[len] = '\0';
				ESP_LOGI(TAG, "Wifi ssid %s", wifi_ssid);
				break;
			case 50:
				//wifi_pass = (char*)rx_buffer;
				//size_t len = ble_rx_buffer_len - 1;
                if (len >= sizeof(wifi_pass)) len = sizeof(wifi_pass) - 1;
                memcpy(wifi_pass, rx_buffer + 1, len);
                wifi_pass[len] = '\0';
				ESP_LOGI(TAG, "Wifi pass %s", wifi_pass);
				break;
			case 51:
				begin_set = false;
				next_state = first = zakaz = true;
				ESP_LOGI(TAG, "Begin settings ready");
				break;
			default:
				ESP_LOGE(TAG, "ERROR! Unkown begin set commands %d", rx_buffer[0]);
		}
	} else {
		tx_buffer[0] = choose_answer();
		ESP_LOGI(TAG, "Received %d, %d", rx_buffer[0], rx_buffer[1]);
		ESP_LOGI(TAG, "Answer %d", tx_buffer[0]);
	}
    
    // Очищаем буфер после обработки
    ble_rx_buffer_len = 0;
   	memset(rx_buffer, 0, sizeof(rx_buffer));
}

// Основная задача BLE
static void ble_task(void *pvParameters) {
	ESP_LOGI(TAG, "ESP32-S3 BLE Application Started");
	ESP_LOGI(TAG, "Device Name: %s", DEVICE_NAME);
	ESP_LOGI(TAG, "Simple control mode - Notifications disabled");
	ESP_LOGI(TAG, "Free heap: %d", esp_get_free_heap_size());
	
	// Включим более подробное логирование BLE
	esp_log_level_set("*", ESP_LOG_VERBOSE);
	esp_log_level_set("BLE_ESP32_S3", ESP_LOG_VERBOSE);
	
    ESP_LOGI(TAG, "Starting BLE task");
    
    memset(&ble_control, 0, sizeof(ble_control));
    ble_control.is_connected = false;
    
    // Дайте системе время на инициализацию
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    ESP_LOGI(TAG, "Free heap before BLE init: %d", esp_get_free_heap_size());
    
    // Инициализация BLE
    ble_init();
    
    // Дайте время на инициализацию BLE
    vTaskDelay(pdMS_TO_TICKS(500));
    
    // Создание сервиса
    ble_create_service();
    
    ESP_LOGI(TAG, "Free heap after BLE init: %d", esp_get_free_heap_size());
   
    
    // Основной цикл задачи
    while (1) {
        // Здесь можно добавить периодические задачи, если нужно
        // Например, обновление данных в TX характеристике
        //tx_buffer[0] = choose_answer();
        if (!zakaz && !go_back) {
			go_back = true;
		}
        NEXT
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    ble_deinit();
    switch_state();
    vTaskDelete(NULL);
}

// ==== ОСНОВНАЯ ЛОГИКА ====

static uint8_t choose_answer() {
	if (first && zakaz) {
		first = false;
		return 0;
	}
	else if (rx_buffer[0] == 52) {
		zakaz = false;
		return 1;
	}
	else if (go_back && rx_buffer[0] != 54) {
		go_back = false;
		return 2;
	}
	else if (rx_buffer[0] == 54) return 3;
	else return ANSWER_ERR;
}


void delete_char(char *str, int pos) {
    int len = strlen(str);
    if (pos < 0 || pos >= len) return;
    memmove(&str[pos], &str[pos + 1], len - pos);
}

static void switch_state() {
	if (state_con == WIFI || state_con == HOTSPOT) {
		xTaskCreate(udp_server_task, "udp_server", 4096, NULL, 5, NULL);
	} else if (state_con == BLE) {
		xTaskCreate(ble_task, "ble_task", 8192, NULL, 5, NULL);
	} else {
		ESP_LOGE(TAG, "Unsupported data transfer type");
	}
}


void app_main(void)
{
	// Инициализция NVS
	esp_err_t ret = nvs_flash_init();
	if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		ESP_ERROR_CHECK(nvs_flash_erase());
		ret = nvs_flash_init();
	}
	ESP_ERROR_CHECK(ret);
	
	ESP_LOGI(TAG, "Start!");
	
	if (state_con == WIFI || state_con == HOTSPOT) {
		xTaskCreate(udp_server_task, "udp_server", 4096, NULL, 5, NULL);
	} else if (state_con == BLE) {
		xTaskCreate(ble_task, "ble_task", 8192, NULL, 5, NULL);
	} else {
		ESP_LOGE(TAG, "Unsupported data transfer type");
	}
}
