#ifndef __MCS_COMM_H__
#define __MCS_COMM_H__

#include "esp_err.h"
#include <stdio.h>
#include <stdbool.h>

// Пины для SPI
#define PIN_MOSI    12
#define PIN_MISO    14
#define PIN_SCLK    13
#define PIN_CS      11

// Базовые параметры SPI
#define SPI_HOST    SPI2_HOST
#define BUFFER_WORDS 32

// Диагностические пины
#define MCS1 GPIO_NUM_16
#define MCS2 GPIO_NUM_15
#define IS GPIO_NUM_46

// Сигналы 
#define BEGIN_SIGN 0xAAA 
#define DIAG_SIGN 0xDDD
#define NONE_SIGN 0x909
#define URGENT_SIGN 0xDA9
#define EMERG_SIRN 0x9EC
#define MANEUVER_SIGN 0xAA9
#define OFF_STATE_SIGN 0x0FF
#define LOW_FLY_SIGN 0x0F1
#define SPI_CHECK_SIGN 0xCC0
#define WORK_BEGIN_SIGN 0xBE8
#define DEEP_SLEEP_SIGN 0xDEE
#define END_WORK_SIGN 0xE9D
#define ALL_OK_SIGN 0xBBB
#define ALL_ERR_SIGN 0xEEE

extern uint32_t tx_data[BUFFER_WORDS];
extern uint32_t rx_data[BUFFER_WORDS];

esp_err_t spi_init(void);

void diag_pins_init(void);

esp_err_t mcs_comm_init(void);

void spi_begin_transaction(void);

void spi_transaction(uint16_t cmd_tx);
__attribute__((weak)) void spi_process_received(uint16_t cmd_rx);

bool spi_get_begin(void);
bool diag_get_stm32_state(void);
bool diag_get_spi_state(void);
bool diag_get_mcs1_state(void);
bool diag_get_mcs2_state(void);
bool diag_get_is_state(void);

#endif /* __MCS_COMM_H__ */