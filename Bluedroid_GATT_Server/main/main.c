#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_nimble_hci.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "BLE_CLIENT";

// UUID (должны совпадать с телефонным приложением)
#define SERVICE_UUID       0x1234
#define CHAR_RX_UUID       0x5678  // ESP → Phone (WRITE)
#define CHAR_TX_UUID       0x5679  // Phone → ESP (NOTIFY)

static uint16_t conn_handle;
static ble_uuid_t *service_uuid;
static ble_uuid_t *char_tx_uuid;
static ble_uuid_t *char_rx_uuid;

static int ble_gap_event(struct ble_gap_event *event, void *arg);
static void ble_app_scan(void);
static void ble_client_on_reset(int reason);
static void ble_client_on_sync(void);

// Буфер для данных
static uint8_t tx_data[20] = {0};
static uint8_t rx_data[20] = {0};
static int data_counter = 0;

// Callback для получения уведомлений
static int ble_gattc_notify_cb(uint16_t conn_handle,
                              uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt,
                              void *arg) {
    ESP_LOGI(TAG, "Received notification, handle: %d", attr_handle);
    
    if (ctxt->om->om_len > 0) {
        ESP_LOGI(TAG, "Data received: len=%d", ctxt->om->om_len);
        for (int i = 0; i < ctxt->om->om_len; i++) {
            ESP_LOGI(TAG, "Byte[%d]: 0x%02X", i, ctxt->om->om_data[i]);
        }
        
        // Отправляем ответ
        tx_data[0] = data_counter++;
        tx_data[1] = 0xAA;
        
        // Здесь нужно отправить данные обратно
        // (требуется реализация отправки)
    }
    
    return 0;
}

// Функция сканирования BLE устройств
static void ble_app_scan(void) {
    struct ble_gap_disc_params disc_params = {
        .itvl = 0x50,     // Scan interval (units of 0.625 ms)
        .window = 0x30,   // Scan window (units of 0.625 ms)
        .filter_policy = 0,
        .limited = 0,
        .passive = 0,
        .filter_duplicates = 0
    };
    
    int rc = ble_gap_disc(0, BLE_HS_FOREVER, &disc_params,
                          ble_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Error initiating scan: %d", rc);
    }
}

// Обработчик событий GAP
static int ble_gap_event(struct ble_gap_event *event, void *arg) {
    struct ble_hs_adv_fields fields;
    int rc;
    
    switch (event->type) {
        case BLE_GAP_EVENT_DISC:
            rc = ble_hs_adv_parse_fields(&fields, event->disc.data,
                                         event->disc.length_data);
            if (rc != 0) {
                return 0;
            }
            
            // Проверяем наличие нужного UUID сервиса в рекламе
            if (fields.svc_data_uuid16 != NULL) {
                for (int i = 0; i < fields.num_svc_data_uuid16; i++) {
                    if (fields.svc_data_uuid16[i] == SERVICE_UUID) {
                        ESP_LOGI(TAG, "Found target device");
                        
                        // Останавливаем сканирование
                        ble_gap_disc_cancel();
                        
                        // Подключаемся к устройству
                        rc = ble_gap_connect(0, &event->disc.addr,
                                            BLE_HS_FOREVER, NULL,
                                            ble_gap_event, NULL);
                        if (rc != 0) {
                            ESP_LOGE(TAG, "Error connecting: %d", rc);
                        }
                        break;
                    }
                }
            }
            break;
            
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                ESP_LOGI(TAG, "Connected to device");
                conn_handle = event->connect.conn_handle;
                
                // Начинаем обнаружение сервисов
                rc = ble_gattc_disc_all_svcs(conn_handle, NULL, NULL);
                if (rc != 0) {
                    ESP_LOGE(TAG, "Failed to discover services: %d", rc);
                }
            } else {
                ESP_LOGE(TAG, "Failed to connect: %d", event->connect.status);
                // Перезапускаем сканирование
                ble_app_scan();
            }
            break;
            
        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "Disconnected");
            conn_handle = 0;
            // Перезапускаем сканирование
            ble_app_scan();
            break;
            
        case BLE_GAP_EVENT_DISC_COMPLETE:
            ESP_LOGI(TAG, "Discovery complete");
            break;
            
        case BLE_GAP_EVENT_NOTIFY_RX:
            ESP_LOGI(TAG, "Notification received");
            // Обработка уведомлений
            break;
            
        default:
            break;
    }
    
    return 0;
}

// Обработчик синхронизации BLE стека
static void ble_client_on_sync(void) {
    int rc;
    
    // Устанавливаем имя устройства
    rc = ble_svc_gap_device_name_set("ESP32-BLE-Client");
    assert(rc == 0);
    
    ESP_LOGI(TAG, "BLE Host Stack synchronized");
    
    // Начинаем сканирование
    ble_app_scan();
}

// Обработчик сброса BLE стека
static void ble_client_on_reset(int reason) {
    ESP_LOGE(TAG, "BLE Host Stack reset: %d", reason);
}

// Задача для BLE хоста
void ble_client_host_task(void *param) {
    ESP_LOGI(TAG, "BLE Host Task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

// Инициализация BLE
void ble_client_init(void) {
    ESP_LOGI(TAG, "Initializing BLE Client");
    
    // Инициализация NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    // Инициализация NimBLE
    ESP_ERROR_CHECK(esp_nimble_hci_and_controller_init());
    
    nimble_port_init();
    
    // Инициализация UUID
    service_uuid = malloc(sizeof(ble_uuid_t));
    char_tx_uuid = malloc(sizeof(ble_uuid_t));
    char_rx_uuid = malloc(sizeof(ble_uuid_t));
    
    ble_uuid16_init(service_uuid, SERVICE_UUID);
    ble_uuid16_init(char_tx_uuid, CHAR_TX_UUID);
    ble_uuid16_init(char_rx_uuid, CHAR_RX_UUID);
    
    // Установка обработчиков
    ble_hs_cfg.reset_cb = ble_client_on_reset;
    ble_hs_cfg.sync_cb = ble_client_on_sync;
    
    // Загрузка GAP и GATT сервисов
    ble_svc_gap_init();
    ble_svc_gatt_init();
    
    // Запуск задачи BLE хоста
    nimble_port_freertos_init(ble_client_host_task);
}

// Задача для периодической отправки данных
void send_data_task(void *pvParameters) {
    while (1) {
        if (conn_handle != 0) {
            // Подготовка данных
            tx_data[0] = data_counter++;
            tx_data[1] = 0x55;
            
            ESP_LOGI(TAG, "Sending data: counter=%d", tx_data[0]);
            
            // Здесь должна быть реализация отправки данных через BLE
            // В NimBLE для отправки данных используется ble_gattc_write_flat()
            // Но для этого нужно знать handle характеристики
            
            // Временная заглушка - просто логируем
            ESP_LOGI(TAG, "Would send data via BLE");
        }
        
        vTaskDelay(pdMS_TO_TICKS(2000)); // Отправка каждые 2 секунды
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "Starting BLE Client application");
    
    // Инициализация BLE
    ble_client_init();
    
    // Запуск задачи отправки данных
    xTaskCreate(send_data_task, "send_data_task", 4096, NULL, 5, NULL);
    
    ESP_LOGI(TAG, "BLE Client started. Searching for phone...");
}