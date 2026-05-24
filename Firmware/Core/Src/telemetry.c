
#include "telemetry.h"
#include "main.h"

void copyData(){
	remoteData.header = 0x30;
	remoteData.alt = bmp.alt;
	for(int i = 0; i < 4; i++){
		remoteData.receiverData[i] = ibusData[i];
	}
	remoteData.wBody[0] = MPU6050.Gx;
	remoteData.wBody[1] = MPU6050.Gy;
	remoteData.wBody[2] = MPU6050.Gz;

	remoteData.aBody[0] = MPU6050.Ax;
	remoteData.aBody[1] = MPU6050.Ay;
	remoteData.aBody[2] = MPU6050.Az;

	for(int i = 0; i < 3; i++){
		remoteData.wEarth[i] = wEarth[i];
	}

	for(int i = 0; i < 3; i++){
		remoteData.vEarth[i] = vEarth[i];
	}

	for(int i = 0; i < 3; i++){
		remoteData.posEarth[i] = pos[i];
	}

	for(int i = 0; i < 3; i++){
		remoteData.rpyEarth[i] = angle[i];
	}

	for(int i = 0; i < 3; i++){
		remoteData.vBody[i] = vBody[i];
	}


	remoteData.isArmed = (ibusData[4] == 2000) ? true : false;
}

HAL_StatusTypeDef TELEMETRY_Transmit(UART_HandleTypeDef* huart)
{
	copyData();
    return HAL_UART_Transmit_DMA(huart, (uint8_t*)&remoteData, sizeof(remoteData));

}


