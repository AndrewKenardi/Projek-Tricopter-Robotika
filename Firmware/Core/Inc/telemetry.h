//#ifndef INC_TELEMETRY_H_
//#define INC_TELEMETRY_H_
//
//#include "main.h"
//#include "BMP280.h"
//#include "MPU6050.h"
//#include "ibus.h"
//
//extern bmp280_t bmp;
//extern MPU6050_t MPU6050;
//extern UART_HandleTypeDef huart2;
//extern uint16_t ibusData[6];
//
//
//typedef struct __attribute__((packed)) {
//	int header;
//	bool isArmed;
//	uint16_t receiverData[4];
//	float aBody[3];
//	double vBody[3];
//	float vEarth[3];
//	float posEarth[3];
//	float wBody[3];
//	float wEarth[3];
//	float rpyEarth[3];
//	float alt;
//}remoteData_t;
//
//extern remoteData_t remoteData;
//
//void TELEMETRY_CopyData();
//HAL_StatusTypeDef TELEMETRY_Transmit(UART_HandleTypeDef *huart);
//
//#endif
