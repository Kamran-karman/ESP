#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_main.h"

// Теги для логирования
static const char *TAG = "BLE_ESP32_S3";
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
static uint8_t rx_buffer[64];      // Для приема данных от клиента
static size_t rx_buffer_len = 0;
static uint8_t tx_buffer[64];      // Для подготовки данных к отправке
static size_t tx_buffer_len = 0;

static esp_ble_adv_params_t adv_params;
static bool adv_data_set_complete = false;
static bool scan_rsp_data_set_complete = false;

// Прототипы функций
static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param);
static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param);
static void ble_init(void);
static void ble_create_service(void);
static void ble_start_advertising(void);
static void ble_task(void *pvParameters);
static void process_received_data(void);

// Обработчик событий GAP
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
        	ESP_LOGE(TAG, "Default GAP");
            break;
    }
}

// Обработчик событий GATTS
// Замените gatts_event_handler на этот код:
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
		    ble_control.is_connected = false;
		    
		    // Очищаем буферы при разрыве соединения
		    rx_buffer_len = 0;
		    tx_buffer_len = 0;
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
		        rsp.attr_value.value[0] = 33;
		        rsp.attr_value.value[1] = 25;
		        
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
		        if (rx_buffer_len > 0) {
		            process_received_data();
		            rx_buffer_len = 0;  // Очищаем буфер после обработки
		        }
		    }
		    break;
			
			case ESP_GATTS_WRITE_EVT:
			    if (param->write.handle == ble_control.char_rx_handle) {
			        ESP_LOGI(TAG, "Write event, is_prep=%d, len=%d", 
			                param->write.is_prep, param->write.len);
			        
			        if (!param->write.is_prep) {
			            // Немедленная запись (без подтверждения)
			            rx_buffer_len = param->write.len;
			            if (rx_buffer_len > sizeof(rx_buffer)) {
			                rx_buffer_len = sizeof(rx_buffer);
			            }
			            
			            memcpy(rx_buffer, param->write.value, rx_buffer_len);
			            ESP_LOGI(TAG, "Received %d bytes", rx_buffer_len);
			            ESP_LOG_BUFFER_HEX(TAG, rx_buffer, rx_buffer_len);
			            
			            // Обрабатываем сразу
			            process_received_data();
			        } else {
			            // Подготовительная запись - сохраняем данные, но не обрабатываем
			            rx_buffer_len = param->write.len;
			            if (rx_buffer_len > sizeof(rx_buffer)) {
			                rx_buffer_len = sizeof(rx_buffer);
			            }
			            
			            memcpy(rx_buffer, param->write.value, rx_buffer_len);
			            ESP_LOGI(TAG, "Prepared write, %d bytes", rx_buffer_len);
			            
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

// Инициализация BLE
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

// Обработка полученных данных
static void process_received_data(void) {
    if (rx_buffer_len == 0) {
        return;
    }
    
    // Пример обработки команд
    uint8_t command[4];
    if (rx_buffer_len < sizeof(command)) {
        memcpy(command, rx_buffer, rx_buffer_len);
        
        ESP_LOGI(TAG, "Command received: %d | %d", command[0], command[1]);
    }
    
    // Очищаем буфер после обработки
    rx_buffer_len = 0;
}

// Основная задача BLE
static void ble_task(void *pvParameters) {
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
        
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/*static void ble_monitor_task(void *pvParameters) {
    while (1) {
        ESP_LOGI(TAG, "BLE State - Connected: %d, Heap: %d", 
                ble_control.is_connected, esp_get_free_heap_size());
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}*/

// Основная функция приложения
void app_main(void) {
    // Инициализация NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    ESP_LOGI(TAG, "ESP32-S3 BLE Application Started");
    ESP_LOGI(TAG, "Device Name: %s", DEVICE_NAME);
    ESP_LOGI(TAG, "Simple control mode - Notifications disabled");
    ESP_LOGI(TAG, "Free heap: %d", esp_get_free_heap_size());
    
    // Включим более подробное логирование BLE
    esp_log_level_set("*", ESP_LOG_VERBOSE);
    esp_log_level_set("BLE_ESP32_S3", ESP_LOG_VERBOSE);
    
    // Запуск задачи BLE
    xTaskCreate(ble_task, "ble_task", 8192, NULL, 5, NULL);
    
    //xTaskCreate(ble_monitor_task, "ble_monitor", 2048, NULL, 1, NULL);
}
