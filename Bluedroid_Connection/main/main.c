#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_log.h"

static const char *TAG = "BLE_SCAN";

// Обработчик событий GAP
static void esp_gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
        case ESP_GAP_BLE_SCAN_RESULT_EVT:
            // Обработка результата сканирования
            if (param->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_RES_EVT) {
                ESP_LOGI(TAG, "KOLVO: %s, RSSI: %d dBm, Addr: " ESP_BD_ADDR_STR,
                         (param->scan_rst.ble_adv != NULL) ? (char*)param->scan_rst.ble_adv : "N/A",
                         param->scan_rst.rssi,
                         ESP_BD_ADDR_HEX(param->scan_rst.bda));
            }
            break;
        case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
        case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
            // Проверка на ошибки запуска сканирования
            if (param->scan_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
                ESP_LOGE(TAG, "Error begin scan");
                return;
            }
            break;
        default:
            break;
    }
}

void start_ble_scan(void) {
    // Инициализация контроллера Bluetooth и Bluedroid
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    esp_bt_controller_init(&bt_cfg);
    esp_bt_controller_enable(ESP_BT_MODE_BLE);

    esp_bluedroid_init();
    esp_bluedroid_enable();

    // Регистрация callback-функции для событий GAP
    esp_ble_gap_register_callback(esp_gap_cb);

    // Настройка и запуск сканирования
    esp_ble_scan_params_t ble_scan_params = {
        .scan_type = BLE_SCAN_TYPE_PASSIVE, // Пассивное сканирование
        .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
        .scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
        .scan_interval = 0x50,
        .scan_window = 0x30,
        .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE
    };
    esp_ble_gap_set_scan_params(&ble_scan_params);
    esp_ble_gap_start_scanning(30); // Сканирование в течение 30 секунд
}

void app_main(void) {
    start_ble_scan();
}