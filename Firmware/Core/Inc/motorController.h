#ifndef INC_MOTORCONTROLLER_H_
#define INC_MOTORCONTROLLER_H_

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_tim.h"
#include "main.h"
#include "ibus.h"
#include "MPU6050.h"

/*
 * PID CONTROL
 */


extern TIM_HandleTypeDef htim3;

typedef enum{
	clcRollRate,
	clcPitchRate,
	clcYawRate,
	clcRoll,
	clcPitch,
	clcYaw
}calculatePidState_t;

typedef struct {
	float kpRoll, kiRoll, kdRoll, prevErrorRoll, integralRoll;

	float kpPitch, kiPitch, kdPitch, prevErrorPitch, integralPitch;

	float kpYaw, kiYaw, kdYaw, prevErrorYaw, integralYaw;

	float kpYawRate, kiYawRate, kdYawRate, prevErrorYawRate, integralYawRate;

	float headingTarget;
}paramPID_t;


void MOTORCONTROLLER_motorInit();
float MOTORCONTROLLER_PID_Update(
                 float setpoint,
                 float measurement,
                 float dt, calculatePidState_t axis, paramPID_t *pid, bool yawClc);
float mapu(uint16_t x, uint16_t in_min, uint16_t in_max, float out_min, float out_max);
float mapf(float x,
           float in_min,
           float in_max,
           float out_min,
           float out_max);
void MOTORCONTROLLER_setMotorThrottle(MPU6050_t* mpuData, uint16_t* ibusData);

#endif
