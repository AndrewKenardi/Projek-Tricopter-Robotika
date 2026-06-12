/*
 * flysky_ibus.h
 *
 *  Created on: Feb 4, 2021
 *      Author: mokhwasomssi
 */


#ifndef __IBUS_H__
#define __IBUS_H__

#include "main.h"           // header from stm32cubemx code generate

extern UART_HandleTypeDef huart1;


/* User configuration */
#define IBUS_UART				(&huart1)
#define IBUS_USER_CHANNELS		14		// Use 6 channels


/* Defines */
#define IBUS_LENGTH				0x20	// 32 bytes
#define IBUS_COMMAND40			0x40	// Command to set servo or motor speed is always 0x40
#define IBUS_MAX_CHANNLES		14


/* Main Functions */
void IBUS_init();
bool IBUS_read(uint16_t* ibus_data);


/* Sub Functions */
bool IBUS_is_valid();
bool IBUS_checksum();
void IBUS_update(uint16_t* ibus_data);
void IBUS_soft_failsafe(uint16_t* ibus_data, uint8_t fail_safe_max);
void IBUS_reset_failsafe();

#endif /* __IBUS_H__ */
