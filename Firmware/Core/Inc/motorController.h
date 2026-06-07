#ifndef INC_MOTORCONTROLLER_H_
#define INC_MOTORCONTROLLER_H_

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_tim.h"
#include "main.h"
#include "ibus.h"
#include "MPU6050.h"

#define remoteMaxValue 1600
#define remoteMinValue 1000




/*
 * PID CONTROL
 */

extern int angle[3];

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
	int kpRoll;
	int kiRoll;
	int kdRoll;
	int prevErrorRoll;
	int integralRoll;

	int kpPitch;
	int kiPitch;
	int kdPitch;
	int prevErrorPitch;
	int integralPitch;

	int kpYaw;
	int kiYaw;
	int kdYaw;
	int prevErrorYaw;
	int integralYaw;

	int kpRollRate;
	int kiRollRate;
	int kdRollRate;
	int prevErrorRollRate;
	int integralRollRate;

	int kpPitchRate;
	int kiPitchRate;
	int kdPitchRate;
	int prevErrorPitchRate;
	int integralPitchRate;
}paramPID_t;


void MOTORCONTROLLER_motorInit();
float MOTORCONTROLLER_PID_Update(
                 float setpoint,
                 float measurement,
                 float dt,
				 int integral,
				 int prevError,
				 int kp,
				 int ki,
				 int kd);
uint16_t map(uint16_t x, int in_min, int in_max, int out_min, int out_max);
void MOTORCONTROLLER_setMotorThrottle(MPU6050_t* mpuData);

#endif
