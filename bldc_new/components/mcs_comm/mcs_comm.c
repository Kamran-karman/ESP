#include <stdio.h>
#include "mcs_comm.h"
#include "esp_err.h"
#include "esp_log.h"
#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include "freertos/projdefs.h"
#include "hal/gpio_types.h"

uint32_t tx_data[BUFFER_WORDS] = {0};
uint32_t rx_data[BUFFER_WORDS] = {0};

static const char* TAG = "mcs_comm";

static bool begin = true;

static bool mcs2 = true;
static bool mcs1 = true;
static bool is = true;

static bool stm32_stable = true; 
static uint8_t s_stm32 = 0;
static uint8_t max_s_stm32 = 6 ;
static uint8_t s_spi = 0;
static uint8_t max_s_spi = 5;
static bool spi = true;

static const TickType_t timeout_ms = pdMS_TO_TICKS(1000);

esp_err_t spi_init(void) {
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = BUFFER_WORDS * 4,
    };
    spi_slave_interface_config_t slave_cfg = {
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 2,
    	.flags = SPI_SLAVE_TXBIT_LSBFIRST | SPI_SLAVE_RXBIT_LSBFIRST ,
    };
    if (spi_slave_initialize(SPI_HOST, &bus_cfg, &slave_cfg, SPI_DMA_CH_AUTO) != ESP_OK) {
		ESP_LOGE(TAG, "Error SPI DMA");
		return ESP_FAIL;
    	// Обработка ошибки
	}
	
	gpio_set_pull_mode(PIN_MOSI, GPIO_PULLUP_ONLY);
	gpio_set_pull_mode(PIN_MISO, GPIO_PULLUP_ONLY);
	gpio_set_pull_mode(PIN_SCLK, GPIO_PULLUP_ONLY);
	gpio_set_pull_mode(PIN_CS, GPIO_PULLUP_ONLY);
	
	return ESP_OK;
}

void diag_pins_init(void) {
	gpio_config_t gpio_cfg = {
		.mode = GPIO_MODE_INPUT,
		.pin_bit_mask = (1ULL << MCS1) | (1ULL << IS),
		.pull_down_en = GPIO_PULLDOWN_ENABLE,
		.pull_up_en = GPIO_PULLUP_DISABLE,
		.intr_type = GPIO_INTR_DISABLE
	};
	gpio_config(&gpio_cfg);
	
	gpio_set_direction(MCS2, GPIO_MODE_OUTPUT);
	gpio_set_level(MCS2, 1);
}

esp_err_t mcs_comm_init(void) {
	esp_err_t ret = spi_init();
	
	diag_pins_init();
	
	return ret;
}

void spi_begin_transaction(void) {
	spi_slave_transaction_t trans = {
        .length = BUFFER_WORDS * 32,   // бит
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
    };
    
    tx_data[0] = BEGIN_SIGN;
    
    while(begin) {
		spi_slave_transmit(SPI_HOST, &trans, portMAX_DELAY);
        
		if (rx_data[0] == BEGIN_SIGN) {
			tx_data[0] = WORK_BEGIN_SIGN;
			spi_slave_transmit(SPI_HOST, &trans, portMAX_DELAY);
			begin = false;
			ESP_LOGI(TAG, "SPI begin working!");
			break;
		} else {
			ESP_LOGW(TAG, "Error!!! 0x%03X is not begin signal!", rx_data[0]);
			vTaskDelay(pdMS_TO_TICKS(1));
		}
	}
}

void spi_transaction(uint16_t cmd_tx) {
	tx_data[0] = cmd_tx;
	
	spi_slave_transaction_t trans = {
        .length = BUFFER_WORDS * 32,   // бит
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
    };
    
    esp_err_t err_trans = spi_slave_queue_trans(SPI_HOST, &trans, timeout_ms * 10);
	if (err_trans != ESP_OK) {
        ESP_LOGE(TAG, "SPI error: %s", esp_err_to_name(err_trans));
	    return;
	}  
	
	spi_slave_transaction_t *ret_trans;
    esp_err_t err = spi_slave_get_trans_result(SPI_HOST, &ret_trans, timeout_ms * 10);
    if (err == ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "No SPI transaction from master (timeout)");
        // Увеличиваем счётчик ошибок, возможно, переключаем состояние
        s_stm32++;
        if (s_stm32 > max_s_stm32) {
            if (!mcs1) stm32_stable = false;
            spi = false;
            is = true;
        }
        return; // переходим к следующему ожиданию
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI error: %s", esp_err_to_name(err));
        return;
    }

    s_stm32 = 0;         // сброс счётчика ошибок
    stm32_stable = true;
    uint16_t cmd_rx = rx_data[0];
    switch (rx_data[0]) {
		case BEGIN_SIGN:
			if (tx_data[0] == BEGIN_SIGN) {
				tx_data[0] = WORK_BEGIN_SIGN;
				spi_process_received(cmd_rx);
				spi_slave_transmit(SPI_HOST, &trans, portMAX_DELAY);
				
			} else {
				tx_data[0] = BEGIN_SIGN;
				spi_process_received(cmd_rx);
				spi_slave_transmit(SPI_HOST, &trans, portMAX_DELAY);
			}
			s_spi = 0;
			break;
		case SPI_CHECK_SIGN:
			tx_data[0] = SPI_CHECK_SIGN;
			spi_process_received(cmd_rx);
			s_spi = 0;
			break;
		case LOW_FLY_SIGN:
			spi_process_received(cmd_rx);
			s_spi = 0;
			break;
		case URGENT_SIGN:
			tx_data[0] = NONE_SIGN;
			spi_process_received(cmd_rx);
			s_spi = 0;
			break;
		case MANEUVER_SIGN:
			tx_data[0] = NONE_SIGN;
			spi_process_received(cmd_rx);
			break;
		case EMERG_SIRN:
			ESP_LOGE(TAG, "Emergency");
			tx_data[0] = EMERG_SIRN;
			mcs2 = false;
			spi_process_received(cmd_rx);
			spi_slave_transmit(SPI_HOST, &trans, portMAX_DELAY);
			s_spi = 0;
			break;
		case DIAG_SIGN:
			spi_process_received(cmd_rx);
			s_spi = 0;
			break;
		default:
			if (tx_data[0] != BEGIN_SIGN) tx_data[0] = SPI_CHECK_SIGN;
			s_spi++;
			spi_process_received(cmd_rx);
			// Возможно пррблемы с SPI
			break;
	}
    
    if (s_spi >= max_s_spi) {
		spi = false;
		is = true;
	} else {
		spi = true;
	}
}

__attribute__((weak)) void spi_process_received(uint16_t cmd_rx) {
    ESP_LOGD(TAG, "RX comand: 0x%03X", cmd_rx);
}

