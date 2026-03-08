#ifndef INC_DATATRANSMIT_H_
#define INC_DATATRANSMIT_H_

#include <stdint.h>
#include <stdio.h>
#include "stm32f4xx_hal.h"   // untuk HAL_StatusTypeDef dan UART_HandleTypeDef
#include "MPU6050.h"          // untuk MPU6050_t
#include "BMP280.h"

typedef struct __attribute__((packed)) {
	float throttle;
	float roll;
	float pitch;
	float yaw;
	uint8_t isArmed;
}remoteData;

void remoteReceive_Start(UART_HandleTypeDef *huart);
HAL_StatusTypeDef dataTransmit(UART_HandleTypeDef *huart, MPU6050_t *gyroData, bmp280_t *bmpData, CRC_HandleTypeDef *hcrc);

#endif
