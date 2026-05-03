
#include "telemetry.h"
#include <string.h>
#include <stdint.h>
#include "main.h"

HAL_StatusTypeDef dataTransmit(UART_HandleTypeDef *huart, MPU6050_t *gyroData, bmp280_t *bmpData)
{
    float dataFloat[] = {
        gyroData->Ax, gyroData->Ay, gyroData->Az,
        gyroData->Gx, gyroData->Gy, gyroData->Gz,
		bmpData->temp, bmpData->press, bmpData->alt,
    };


    uint8_t transmitBuffer[sizeof(dataFloat)];

    memcpy(transmitBuffer, dataFloat, sizeof(dataFloat));
    HAL_UART_Transmit(huart, transmitBuffer, sizeof(transmitBuffer), HAL_MAX_DELAY);
	return HAL_OK;
}


