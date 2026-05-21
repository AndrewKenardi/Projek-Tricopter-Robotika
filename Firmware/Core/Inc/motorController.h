#ifndef INC_MOTORCONTROLLER_H_
#define INC_MOTORCONTROLLER_H_

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_tim.h"
#include "main.h"
#include <stdbool.h>

extern TIM_HandleTypeDef htim3;

typedef struct {
	int m1Throttle;
	int m2Throttle;
	int m3Throttle;
	int servoTilt;



} motorControl_t;


void motorInit();
void clcThrottle();
void throttleControl(uint8_t th1, uint8_t th2, uint8_t th3, uint8_t servoTilt);

#endif
