#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "driver/spi_slave.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "hal/gpio_types.h"
#include "soc/gpio_num.h"
#include "spi_signals.h"
#include "esp_timer.h"

// Пины SPI (согласованы с мастером)
#define PIN_MOSI    12
#define PIN_MISO    14
#define PIN_SCLK    13
#define PIN_CS      11

#define SPI_HOST    SPI2_HOST
#define BUFFER_WORDS 32

#define MCS1 GPIO_NUM_16
#define MCS2 GPIO_NUM_15
#define IS GPIO_NUM_46

#define MCS2_ADDR 0x0D1

#define PERIOD_DIAG 3000

enum state_con {STABLE, PROBLEM, UNKOWN};
typedef struct {
	unsigned int addr;
	enum state_con state;
} connection_t;

connection_t cons[BUFFER_WORDS];

static const char *TAG = "SPI_SLAVE";
static bool diag = false;
static bool mcs2 = true;
static bool mcs1 = true;
static bool stm32_stable = true; 
static uint8_t s_stm32 = 0;
static uint8_t max_s_stm32 = 6 ;
static uint8_t s_spi = 0;
static uint8_t max_s_spi = 15;
static bool spi = true;
static bool is = true;

static uint8_t s_low = 0;
static bool low_fly = false;

long s = 0;

// Глобальные буферы
uint32_t spi_tx_data[BUFFER_WORDS] = {0};
uint32_t spi_rx_data[BUFFER_WORDS] = {0};

enum tx_state {BEGIN, DIAG, URGENT, MANEUVER, EMERG, SPI_CHECK, LOW_FLY_T, ERR};
enum rx_state {BEGIN_RX, DIAG_RX, WORK_BEGIN, EMERG_RX, NONE, LOW_FLY, ERRX};
enum tx_state tx = BEGIN;
enum rx_state rx = BEGIN_RX;
uint32_t array[64];
// Инициализация SPI в режиме Slave
// Инициализация SPI в режиме Slave
void spi_slave_init(void) {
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
		return;
    	// Обработка ошибки
	}
}

// Задача, обслуживающая SPI
void spi_slave_task(void *pvParameters) {
    spi_slave_transaction_t trans = {
        .length = BUFFER_WORDS * 32,   // бит
        .tx_buffer = spi_tx_data,
        .rx_buffer = spi_rx_data,
    };

    spi_tx_data[0] = BEGIN_SIGN;
	while (1) {
		spi_slave_queue_trans(SPI_HOST, &trans, portMAX_DELAY);
		s = (s < 100000) ? s + 1 : 0;
        // Дождаться, пока мастер выполнит передачу
        spi_slave_transaction_t *ret_trans;
        spi_slave_get_trans_result(SPI_HOST, &ret_trans, portMAX_DELAY);
		if (spi_rx_data[0] == BEGIN_SIGN) {
			ESP_LOGI(TAG, "Begin signal 0xAAA");
			tx = BEGIN;
			rx = WORK_BEGIN;
			spi_tx_data[0] = WORK_BEGIN_SIGN;
			break;
		} else {
			tx = ERR;
			ESP_LOGE(TAG, "Error!!! 0x%03X is not begin signal!", spi_rx_data[0]);
		}
		vTaskDelay(1);
	}
	
	spi_slave_queue_trans(SPI_HOST, &trans, portMAX_DELAY);
	
	const TickType_t timeout_ms = pdMS_TO_TICKS(1005);
    while (1) {
        // Поставить транзакцию в очередь (неблокирующий вызов)
        spi_tx_data[0] = LOW_FLY_SIGN;
        
        
        esp_err_t err_trans = spi_slave_queue_trans(SPI_HOST, &trans, timeout_ms * 10);
		if (err_trans != ESP_OK) {
	        ESP_LOGE(TAG, "SPI error: %s", esp_err_to_name(err_trans));
		    //vTaskDelay(timeout_ms * 3);
		    // Можно попробовать принудительно сбросить SPI или переинициализировать
		    continue;
		}    
		else {
			
        	//ESP_LOGI(TAG, "Trans1");
			s_stm32++;
	        if (s_stm32 > max_s_stm32) {
	            if (!mcs1) stm32_stable = false;
	            spi = false;
	            is = true;
	        }
		}
		s = (s < 100000) ? s + 1: 0;
 
        // Дождаться, пока мастер выполнит передачу
    	//ESP_LOGI(TAG, "Trans3");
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
	        continue; // переходим к следующему ожиданию
	    } else if (err != ESP_OK) {
			//ESP_LOGE(TAG, "Trans5");
	        ESP_LOGE(TAG, "SPI error: %s", esp_err_to_name(err));
	        continue;
	    }
	    
	    // Если дошли сюда – транзакция успешно завершена, значит мастер активен
	    s_stm32 = 0;         // сброс счётчика ошибок
	    stm32_stable = true;
		
        // Здесь можно обработать принятые данные (rx_data) от мастера
        switch (spi_rx_data[0]) {
			case BEGIN_SIGN:
				if (spi_tx_data[0] == BEGIN_SIGN) {
					tx = WORK_BEGIN;
					spi_tx_data[0] = WORK_BEGIN_SIGN;
					spi_slave_queue_trans(SPI_HOST, &trans, portMAX_DELAY);
					err = spi_slave_get_trans_result(SPI_HOST, &ret_trans, portMAX_DELAY);
					
				} else {
					spi_tx_data[0] = BEGIN_SIGN;
					spi_slave_queue_trans(SPI_HOST, &trans, portMAX_DELAY);
					err = spi_slave_get_trans_result(SPI_HOST, &ret_trans, portMAX_DELAY);
				}
				s_spi = 0;
				break;
			case SPI_CHECK_SIGN:
				spi_tx_data[0] = DIAG_SIGN;
				s_spi = 0;
				tx = SPI_CHECK;
				break;
			case LOW_FLY_SIGN:
				for (uint8_t i = 1; i < BUFFER_WORDS; i++) {
					//ESP_LOGE(TAG, "\tDanger dist on addr 0x%03X", rx_data[i]);
					array[i-1] = spi_rx_data[i];
				}
				tx = LOW_FLY_T;
				s_spi = 0;
				break;
			case URGENT_SIGN:
				spi_tx_data[0] = NONE_SIGN;
				//ESP_LOGI(TAG, "Emergency maneuver (0x%03X)", rx_data[0]);
				for (uint8_t i = 1; i < BUFFER_WORDS; i++) {
					//ESP_LOGE(TAG, "\tDanger dist on addr 0x%03X", rx_data[i]);
					array[i-1] = spi_rx_data[i];
				}
				tx = URGENT;
				rx = NONE;
				//ESP_LOGE(TAG, "Urgent");
				s_spi = 0;
				break;
			case MANEUVER_SIGN:
				spi_tx_data[0] = NONE_SIGN;
				//ESP_LOGI(TAG, "Normal maneuver (0x%03X)", rx_data[0]);
				tx = MANEUVER;
				rx = NONE;
				for (uint8_t i = 1; i < BUFFER_WORDS; i+=2) {
					//if (i >= BUFFER_WORDS || i+1 >= BUFFER_WORDS) break;
					//ESP_LOGE(TAG, "\tAddr 0x%03X, dist: %u", rx_data[i], rx_data[i+1]);
					array[i-1] = spi_rx_data[i];
				}
				s_spi = 0;
				break;
			case EMERG_SIRN:
				//ESP_LOGE(TAG, "Emergency");
				spi_tx_data[0] = EMERG_SIRN;
				tx = EMERG;
				rx = EMERG_RX;
				mcs2 = false;
				spi_slave_queue_trans(SPI_HOST, &trans, portMAX_DELAY);
				err = spi_slave_get_trans_result(SPI_HOST, &ret_trans, timeout_ms);
				s_spi = 0;
				break;
			case DIAG_SIGN:
				//ESP_LOGI(TAG, "Diag");
				//vTaskDelay(pdMS_TO_TICKS(1000));
				tx = DIAG;
				if (low_fly) {
					continue;
				}
				if (diag) {
					diag = false;
					spi_tx_data[0] = DIAG_SIGN;
					rx = DIAG_RX;
				}
				else {
					spi_tx_data[0] = NONE_SIGN;
					rx = NONE;
				}
	
				if (spi_rx_data[1] == ALL_OK_SIGN) { //ESP_LOGI(TAG, "All connections it is OK!"); 
					array[0] = 0xADC;
				}
				else if (spi_rx_data[1] == ALL_ERR_SIGN) { //ESP_LOGE(TAG, "All connections with problems!!!"); 
					array[0] = 0xEFF;
				}
				else {
					//ESP_LOGW(TAG, "Connections with problem: ");
					uint8_t s = 0;
					for (uint8_t i = 1; i < BUFFER_WORDS; i++) {
						//ESP_LOGW(TAG, "\tConnection with addr 0x%03X", rx_data[i]);
						array[i-1] = spi_rx_data[i];
						if (spi_rx_data[i] == MCS2_ADDR) {
							s++;
						}
					}
					if (s == 0) mcs2 = true;
				}
				s_spi = 0;
				break;
			default:
				if (spi_tx_data[0] != BEGIN_SIGN) {
					//tx_data[0] = SPI_CHECK_SIGN;
					s_spi++;
					ESP_LOGW(TAG, "Trash %03x", spi_rx_data[0]);
				} 
				
				tx = ERR;
				// Возможно пррблемы с SPI
				
				break;
		}
		
		if (s_spi >= max_s_spi) {
			spi_tx_data[0] = SPI_CHECK_SIGN;
			
			s_spi = 0;
			//spi = false;
			//is = true;
		} else {
			spi = true;
		}
		//ESP_LOGI(TAG, "TX = %03X, RX = %03X", tx_data[0], rx_data[0]);
	
        // Пауза не нужна – задача сразу переходит к следующему циклу,
        // ожидая нового вызова от мастера.
    }
    vTaskDelete(NULL);
}

static void timer_callback(void *arg) {
	
	s_low++;
	bool k = false;
	if (s_low >= 4 && k) {
		s_low = 0;
		low_fly = !low_fly;
		if (low_fly) {
			spi_tx_data[0] = LOW_FLY_SIGN;
			rx = LOW_FLY;
		} else {
			spi_tx_data[0] = OFF_STATE_SIGN;
		}
		ESP_LOGI(TAG, "Low Fly (rx 0x%03x) (tx 0x%03x)", spi_rx_data[0], spi_tx_data[0]);
	} else {
		if (!diag) {
			spi_tx_data[0] = DIAG_SIGN;
			diag = true;
		}
		
		ESP_LOGI(TAG, "Diagnostika (rx 0x%03x) (tx 0x%03x)", spi_rx_data[0], spi_tx_data[0]);
	}
}

void app_main(void) {
    spi_slave_init();
    
    gpio_set_pull_mode(PIN_MOSI, GPIO_FLOATING);
	gpio_set_pull_mode(PIN_MISO, GPIO_FLOATING);
	gpio_set_pull_mode(PIN_SCLK, GPIO_PULLDOWN_ONLY);
	gpio_set_pull_mode(PIN_CS, GPIO_PULLUP_ONLY);
	
	gpio_set_direction(MCS1, GPIO_MODE_INPUT);
	gpio_set_direction(MCS2, GPIO_MODE_OUTPUT);
	gpio_set_direction(IS, GPIO_MODE_INPUT);
	
	gpio_set_level(MCS2, 1);
	
	const esp_timer_create_args_t timer_args = {
		.callback = &timer_callback,
		.name = "diagnostika",
	};
	
	esp_timer_handle_t timer_handle = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer_handle));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer_handle, PERIOD_DIAG * 333));

    // Создаём задачу с приоритетом 2 (чуть выше idle)
    xTaskCreate(spi_slave_task, "spi_slave_task", 4096, NULL, 10, NULL);


    // Остальная логика ESP32 может выполняться параллельно
    while(0) {
		ESP_LOGI(TAG, "TX = %03X, RX = %03X | Height %u | %u", spi_tx_data[0], spi_rx_data[0], array[0], array[1]);
		vTaskDelay(pdMS_TO_TICKS(1000));
	}
    
    while (1) {
		ESP_LOGI(TAG, "S = %ld", s);
        //if(stm32_stable && !mcs1) {
		uint8_t cur_state = gpio_get_level(MCS1);
		if (cur_state == 1 && !mcs1) {
			ESP_LOGI(TAG, "STM32 stable");
			mcs1 = true;
			stm32_stable = true;
			
		} else if (cur_state == 0) {
			
			if (mcs1) {
				stm32_stable = false;
				mcs1 = false;	
				ESP_LOGW(TAG, "STM32 or MCS1 is not work!");
			}
			else {
				if (!stm32_stable) { 
					ESP_LOGE(TAG, "STM32 is not work!!!"); 
					spi_tx_data[0] = BEGIN_SIGN;
				}
				else { ESP_LOGW(TAG, "STM32 stable, but MCS1 is not work!"); }
			}
		}
		//}
		
		//if(spi && !is) {
		cur_state = gpio_get_level(IS);
		if (cur_state == 1 && !is && stm32_stable) {
			ESP_LOGI(TAG, "SPI interface normal");
			spi = is = true;
		} else if (cur_state == 0) { 
			if (is && spi) { 
				ESP_LOGW(TAG, "SPI or IS is not work!"); 
				is = spi = false;
			}
			else {
				if (!spi) {
					ESP_LOGE(TAG, "SPI interface not work");
				} else {
					ESP_LOGW(TAG, "SPI interface normal, but line IS not work");
				}
			}
		}
		//}
		
		
		ESP_LOGI(TAG, "TX state %d, RX state %d", rx, tx);
		if (!mcs2) { ESP_LOGW(TAG, "MCS2 its traching"); } 
		if (tx == ERR) {
			ESP_LOGE(TAG, "ERROR RX, RX, RX!!!");
		} else if (tx != BEGIN) {
			if (tx == EMERG) {
				ESP_LOGW(TAG, "Emergency");
			}
			else if (tx == DIAG) {
				if (array[0] == 0xadc) {
					array[0] = 0;
					ESP_LOGI(TAG, "All okey");
				} else if (array[0] == 0xeff) {
					ESP_LOGE(TAG, "All problems");
					array[0] = 0;
				}
				else { 
					ESP_LOGW(TAG, "Problem addresses (0x%u):", array[0]);
					for (uint8_t i = 0; i < 64; i++) {
						if (array[i] != 0) {
							ESP_LOGW(TAG, "\t(P) Addr 0x%03x [%d]", array[i], i);
							array[i] = 0;
						}
					}
				}
			} else if (tx == URGENT) {
				ESP_LOGW(TAG, "Urgent addresses: ");
				for (uint8_t i = 0; i < 64; i++) {
					if (array[i] != 0) {
						ESP_LOGW(TAG, "\t(U) Addr 0x%03x", array[i]);
						array[i] = 0;
					}
				}
			} else if (tx == MANEUVER) {
				ESP_LOGW(TAG, "Maneuver addresses: ");
				for (uint8_t i = 0; i < 64; i+=2) {
					if (array[i] != 0) {
						ESP_LOGW(TAG, "\t(M) Addr 0x%03x, dist %u", array[i], array[i+1]);
						array[i] = 0;
						array[i+1] = 0;
					}
				}
			} else if (tx == LOW_FLY_T) {
				ESP_LOGI(TAG, "LOW FLY. Height: ");
				for (uint8_t i = 0; i < 64; i++) {
					if (array[i] != 0) {
						ESP_LOGW(TAG, "\t(LF) Addr 0x%03x, dist %u", array[i], array[i+1]);
						array[i] = 0;
						//array[i+1] = 0;
					}
					
				}
			}
		}
		

        vTaskDelay(pdMS_TO_TICKS(1000));
        //vTaskDelay(100);
    }
}