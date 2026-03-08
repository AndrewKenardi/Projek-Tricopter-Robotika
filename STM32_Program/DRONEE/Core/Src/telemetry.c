
#include "telemetry.h"
#include <string.h>
#include <stdint.h>
#include "main.h"

HAL_StatusTypeDef dataTransmit(UART_HandleTypeDef *huart, MPU6050_t *gyroData, bmp280_t *bmpData, CRC_HandleTypeDef *hcrc)
{
	//uint32_t crc;
    float dataFloat[] = {
        gyroData->Ax, gyroData->Ay, gyroData->Az,
        gyroData->Gx, gyroData->Gy, gyroData->Gz,
		bmpData->temp, bmpData->press, bmpData->alt,
    };

//    __HAL_CRC_DR_RESET(hcrc);
//    crc = HAL_CRC_Calculate(hcrc, (uint32_t*)dataFloat, sizeof(dataFloat)/4);

    uint8_t transmitBuffer[sizeof(dataFloat)]; //+ sizeof(crc)

    memcpy(transmitBuffer, dataFloat, sizeof(dataFloat));
    //memcpy(buffer + sizeof(dataFloat), &crc, sizeof(crc));
    HAL_UART_Transmit(huart, transmitBuffer, sizeof(transmitBuffer), HAL_MAX_DELAY);
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
	  return HAL_OK;
}


