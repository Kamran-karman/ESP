#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "hal/gpio_types.h"

// Конфигурация пинов SPI (настройте под вашу плату)
#define SPI_HOST    SPI2_HOST  // Можно использовать SPI2_HOST или SPI3_HOST
#define PIN_MOSI    11
#define PIN_MISO    13
#define PIN_CLK     12
#define PIN_CS      10

#define CLOCK_SPEED 20 * 1000 * 1000

// Длина данных (32 бита = 4 байта)
#define DATA_LEN    4
#define SPI_BUFFER_LEN 36

// Теги для логов
static const char *TAG = "SPI_FULL_DUPLEX";

// Структура для хранения дескриптора SPI устройства
static spi_device_handle_t spi_dev;

// Функция инициализации SPI в полнодуплексном режиме
void spi_init_full_duplex(void) {
    esp_err_t ret;

    // Конфигурация шины SPI
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32 * 8, // Максимальный размер передачи
        .flags = 0,                // Флаги шины (обычно 0)
    };

    // Инициализация шины SPI
    ret = spi_bus_initialize(SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    ESP_ERROR_CHECK(ret);

    // Конфигурация SPI устройства для полнодуплексного режима
    spi_device_interface_config_t dev_cfg = {
        .command_bits = 0,      // Без командных битов
        .address_bits = 0,      // Без адресных битов
        .dummy_bits = 0,        // Без фиктивных битов
        .mode = 0,              // Режим SPI (0-3) - настройте под ваше устройство
        .clock_speed_hz = CLOCK_SPEED, // Частота 1 МГц
        .spics_io_num = PIN_CS, // Пин выбора ведомого (CS)
        
        // ВАЖНО: Для полнодуплексного режима убираем флаг SPI_DEVICE_HALFDUPLEX
        // Можно добавить SPI_DEVICE_FULL_DUPLEX, но в ESP-IDF обычно это режим по умолчанию
        .flags = SPI_DEVICE_TXBIT_LSBFIRST | SPI_DEVICE_RXBIT_LSBFIRST,             
        
        .queue_size = 1,        // Размер очереди транзакций
        .pre_cb = NULL,         // Callback перед передачей (опционально)
        .post_cb = NULL,        // Callback после передачи (опционально)
        
        // Настройки для DMA (рекомендуется для полнодуплексного режима)
        .duty_cycle_pos = 128,   // Скважность тактового сигнала (по умолчанию)
        .cs_ena_pretrans = 0,    // Количество тактов CS перед передачей
        .cs_ena_posttrans = 0,   // Количество тактов CS после передачи
        .input_delay_ns = 0,     // Задержка входа
    };

    // Добавление устройства к шине SPI
    ret = spi_bus_add_device(SPI_HOST, &dev_cfg, &spi_dev);
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "SPI init");
}

// Функция передачи данных в полнодуплексном режиме (32 бита)
esp_err_t spi_transmit_receive_data(uint32_t *data_out, uint32_t *data_in, size_t num_words) {
    esp_err_t ret;
    spi_transaction_t trans = {
        .length = num_words * 32,        // 32 бита на слово
        .tx_buffer = data_out,
        .rx_buffer = data_in,
        .flags = 0,
    };
    ret = spi_device_transmit(spi_dev, &trans);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI transmit error: %s", esp_err_to_name(ret));
    }
    return ret;
}

void app_main(void) {
	//gpio_set_direction(48, GPIO_MODE_INPUT_OUTPUT);
	gpio_set_direction(45, GPIO_MODE_INPUT);
	
	gpio_set_pull_mode(PIN_MOSI, GPIO_PULLUP_ONLY);
	gpio_set_pull_mode(PIN_MISO, GPIO_PULLUP_ONLY);
	gpio_set_pull_mode(PIN_CLK, GPIO_PULLUP_ONLY);
    // Инициализация SPI в полнодуплексном режиме
    spi_init_full_duplex();
    
    // Даем время на инициализацию
    vTaskDelay(pdMS_TO_TICKS(100));
    
    uint32_t tx_data[SPI_BUFFER_LEN] = {0};
	uint32_t rx_data[SPI_BUFFER_LEN] = {0};
    
    // Основной цикл
    while (1) {
        // Тестирование полнодуплексного режима
/*		if (gpio_get_level(45) > 0) {
			printf("VAL 1\n");
		} else {
			printf("VAL 0\n");
		}*/
        spi_transmit_receive_data(tx_data, rx_data, SPI_BUFFER_LEN);
        printf("______________________________________________________________________\n");
        for (int8_t i = 0; i < SPI_BUFFER_LEN-10; i += 2) {
			ESP_LOGI(TAG, "Addr: 0o%o, Dist: %u mm", rx_data[i+1], rx_data[i]);
		}
		//ESP_LOGI(TAG, "Addr: %o, Dist: %u mm", rx_data[1], rx_data[0]);
		//ESP_LOGI(TAG, "Addr: %o, Dist: %u mm", rx_data[3], rx_data[2]);
		printf("______________________________________________________________________\n");
        
        
        // Пауза между тестами
        //ESP_LOGI(TAG, "Pause 2 sec...");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}