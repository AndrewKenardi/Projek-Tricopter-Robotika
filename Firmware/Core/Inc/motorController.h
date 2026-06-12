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
	int kpRoll;
	int kiRoll;
	int kdRoll;
	int prevErrorRoll;
	int integralRoll;

	float kpPitch;
	float kiPitch;
	float kdPitch;
	float prevErrorPitch;
	float integralPitch;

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

	int kpYawRate;
	int kiYawRate;
	int kdYawRate;
	int prevErrorYawRate;
	int integralYawRate;

	float headingTarget;
	double dt;

	float roll;
	float pitch;
	float yaw;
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
				 int kd,
				 bool yawClc);
int mapu(uint16_t x, uint16_t in_min, uint16_t in_max, int out_min, int out_max);
float mapf(uint16_t x,
           float in_min,
           float in_max,
           float out_min,
           float out_max);
void MOTORCONTROLLER_setMotorThrottle(MPU6050_t* mpuData, uint16_t* ibusData);

#endif
