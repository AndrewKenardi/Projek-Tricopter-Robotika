#include <sys/_stdint.h>
#include "motorController.h"
#include "ibus.h"

extern int ibus_data[IBUS_USER_CHANNELS];
extern paramPID_t paramPID;
extern MPU6050_t MPU6050;
extern uint16_t motorThrottle[3];

#define YAW_CENTER 1500
#define YAW_DEADBAND 50

bool yawHoldActive = false;
double timerPID = 0;

/*CH1: M1, CH2: M2, CH3: M3, CH4: SERVO */
/*Ibus Data 0:Roll; 1:Pitch; 2: Throttle; 3: Yaw; 4: isArmed  */

int mapu(uint16_t x, uint16_t in_min, uint16_t in_max, int out_min, int out_max) {
    return (x - in_min) * (out_max - out_min) /
           (in_max - in_min) + out_min;
}

float mapf(uint16_t x,
           float in_min,
           float in_max,
           float out_min,
           float out_max)
{
    return (x - in_min) *
           (out_max - out_min) /
           (in_max - in_min) +
           out_min;
}


/*Inisialisasi PWM Motor dan Servo, 50Hz */
void MOTORCONTROLLER_motorInit(){
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

	TIM3->CCR1 = 1000;
	TIM3->CCR2 = 1000;
	TIM3->CCR3 = 1000;
	TIM3->CCR4 = 1000;

	paramPID.kpRoll = 1;
	paramPID.kiRoll = 0;
	paramPID.kdRoll = 0;

	paramPID.kpPitch = 1;
	paramPID.kiPitch = 0;
	paramPID.kdPitch = 0;

	paramPID.kpYaw = 1;
	paramPID.kiYaw = 0;
	paramPID.kdYaw = 0;

	paramPID.kpRollRate = 1;
	paramPID.kiRollRate = 0;
	paramPID.kdRollRate = 0;

	paramPID.kpPitchRate = 1;
	paramPID.kiPitchRate = 0;
	paramPID.kdPitchRate = 0;

	paramPID.kpYawRate = 1;
	paramPID.kiYawRate = 0;
	paramPID.kdYawRate = 0;


	HAL_Delay(2000);

}

float MOTORCONTROLLER_PID_Update(
                 float setpoint,
                 float measurement,
                 float dt,
				 int integral,
				 int prevError,
				 int kp,
				 int ki,
				 int kd,
				 bool yawClc)
{
    float error;
    float derivative;
    float output;

    error = setpoint - measurement;

    if(yawClc){
        while(error > 180)
            error -= 360;

        while(error < -180)
            error += 360;
    }

    // Integral
    integral += error * dt;

    // Derivative
    derivative = (error - prevError) / dt;

    // PID Output
    output =
        (kp * error) +
        (ki * integral) +
        (kd * derivative);

    prevError = error;

    return output;
}


void MOTORCONTROLLER_setMotorThrottle(MPU6050_t* mpuData, uint16_t* ibusData){
	float output[9] = {0};
	yawHoldActive = true;

	int rollInput, pitchInput, yawRateInput;
	float roll, pitch, yaw;

	paramPID.dt = (double)(HAL_GetTick() - timerPID) / 1000;
	timerPID = HAL_GetTick();

	if(abs(ibusData[3] - YAW_CENTER) >  YAW_DEADBAND){
		yawHoldActive = false;
		yawRateInput = mapu(ibusData[3], 1000, 2000, -20, 20);
		output[5] = MOTORCONTROLLER_PID_Update(yawRateInput, mpuData->Gz, paramPID.dt, paramPID.integralYawRate, paramPID.prevErrorYawRate, paramPID.kpYawRate, paramPID.kiYawRate, paramPID.kdYawRate, 0);

	}else{

		if(!yawHoldActive){
			paramPID.headingTarget = mpuData->heading;
			yawHoldActive = true;
		}

		output[2] = MOTORCONTROLLER_PID_Update(paramPID.headingTarget, (double)mpuData->heading, paramPID.dt, paramPID.integralYaw, paramPID.prevErrorYaw, paramPID.kpYaw, paramPID.kiYaw, paramPID.kdYaw, 1);
		output[5] = MOTORCONTROLLER_PID_Update(output[2], mpuData->Gz, paramPID.dt, paramPID.integralYawRate, paramPID.prevErrorYawRate, paramPID.kpYawRate, paramPID.kiYawRate, paramPID.kdYawRate, 0);

	}/////

	volatile float thrust = (float)ibusData[2];

	rollInput = (int)mapu(ibusData[0], 1000, 2000, -5, 5);
	pitchInput = (int)mapu(ibusData[1], 1000, 2000, -5, 5);

	output[0] = MOTORCONTROLLER_PID_Update(rollInput, mpuData->KalmanAngleX, paramPID.dt, paramPID.integralRoll, paramPID.prevErrorRoll, paramPID.kpRoll, paramPID.kiRoll, paramPID.kdRoll, 0);
	output[1] = MOTORCONTROLLER_PID_Update(pitchInput, mpuData->KalmanAngleY, paramPID.dt, paramPID.integralPitch, paramPID.prevErrorPitch, paramPID.kpPitch, paramPID.kiPitch, paramPID.kdPitch, 0);


	output[3] = MOTORCONTROLLER_PID_Update(output[0], mpuData->GxKalman, paramPID.dt, paramPID.integralRollRate, paramPID.prevErrorRollRate, paramPID.kpRollRate, paramPID.kiRollRate, paramPID.kdRollRate, 0);
	output[4] = MOTORCONTROLLER_PID_Update(output[1], mpuData->GyKalman, paramPID.dt, paramPID.integralPitchRate, paramPID.prevErrorPitchRate, paramPID.kpPitchRate, paramPID.kiPitchRate, paramPID.kdPitchRate, 0);

	paramPID.roll = output[3];
	paramPID.pitch = output[4];
	paramPID.yaw = output[5];

	//mT[0]: kiri depan; mT[1]: belakang; mT[2] kanan depan, mT[3]: servo;
	motorThrottle[0] = thrust + roll + pitch;
	motorThrottle[2] = thrust - roll + pitch;
	motorThrottle[1] = (thrust + (thrust-1000)) - (pitch*2) + 10;
	motorThrottle[3] = 18700;

	for(int i = 0; i < 3; i++){
		if(motorThrottle[i] >= 2000){
			motorThrottle[i] = 2000;
		} else if(motorThrottle[i] <= 1000){
			motorThrottle[i] = 1000;
		}
	}

	if(motorThrottle[3] >= 19200){
		motorThrottle[3] = 19200;

	}else if(motorThrottle[3] <= 18200){
		motorThrottle[3] = 18200;
	}

	TIM3->CCR1 = motorThrottle[0];
	TIM3->CCR2 = motorThrottle[1];
	TIM3->CCR3 = motorThrottle[2];
	TIM1->CCR2 = motorThrottle[3];

}





