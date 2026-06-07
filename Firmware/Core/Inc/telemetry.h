#ifndef INC_TELEMETRY_H_
#define INC_TELEMETRY_H_

#include "main.h"
#include "BMP280.h"
#include "MPU6050.h"
#include "ibus.h"

HAL_StatusTypeDef TELEMETRY_Transmit(UART_HandleTypeDef* huart, MPU6050_t * data);

#endif
