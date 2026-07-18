/*
 * spi_signals.h
 *
 *  Created on: 25 апр. 2026 г.
 *      Author: user
 */

#ifndef MAIN_SPI_SIGNALS_H_
#define MAIN_SPI_SIGNALS_H_

#define BEGIN_SIGN 0xAAA 
#define DIAG_SIGN 0xDDD
#define RPS_SIGN 0xD2D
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

#endif /* MAIN_SPI_SIGNALS_H_ */
