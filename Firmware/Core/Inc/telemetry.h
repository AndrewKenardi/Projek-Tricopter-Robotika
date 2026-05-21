#ifndef INC_TELEMETRY_H_
#define INC_TELEMETRY_H_

#include "main.h"
#include "BMP280.h"
#include "MPU6050.h"

typedef struct __attribute__((packed)) {
	float throttle;
	float roll;
	float pitch;
	float yaw;
	uint8_t isArmed;
}remoteData;

void remoteReceive_Start(UART_HandleTypeDef *huart);
HAL_StatusTypeDef dataTransmit(UART_HandleTypeDef *huart, MPU6050_t *gyroData, bmp280_t *bmpData);

#endif
