#include "telemetry.h"
#include "main.h"
#include "MPU6050.h"

HAL_StatusTypeDef TELEMETRY_Transmit(UART_HandleTypeDef* huart, MPU6050_t * data)
{
    return HAL_UART_Transmit_DMA(huart, (uint8_t*)&data, 144);


}

