#ifndef INC_MOTORCONTROLLER_H_
#define INC_MOTORCONTROLLER_H_

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_tim.h"
#include "main.h"
#include "ibus.h"

extern TIM_HandleTypeDef htim3;


void MOTORCONTROLLER_motorInit();
void MOTORCONTROLLER_setMotorThrottle(uint16_t* ibusData);
//void throttleControl(uint8_t th1, uint8_t th2, uint8_t th3, uint8_t servoTilt);

#endif
