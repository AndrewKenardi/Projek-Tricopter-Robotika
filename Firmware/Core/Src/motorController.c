#include "motorController.h"
#include "ibus.h"

extern int ibus_data[6];
extern paramPID_t paramPID;
extern MPU6050_t MPU6050;
extern uint16_t motorThrottle[3];

/*CH1: M1, CH2: M2, CH3: M3, CH4: SERVO */
/*Ibus Data 0:Roll; 1:Pitch; 2: Throttle; 3: Yaw; 4: isArmed  */

uint16_t map(uint16_t x, int in_min, int in_max, int out_min, int out_max) {
    return (x - in_min) * (out_max - out_min) /
           (in_max - in_min) + out_min;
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
	paramPID.kiRoll = 1;
	paramPID.kdRoll = 1;

	paramPID.kpPitch = 1;
	paramPID.kiPitch = 1;
	paramPID.kdPitch = 1;

	paramPID.kpYaw = 1;
	paramPID.kiYaw = 1;
	paramPID.kdYaw = 1;

	paramPID.kpRollRate = 1;
	paramPID.kiRollRate = 1;
	paramPID.kdRollRate = 1;

	paramPID.kpPitchRate = 1;
	paramPID.kiPitchRate = 1;
	paramPID.kdPitchRate = 1;

	HAL_Delay(5000);
	TIM3->CCR1 = 1100;
	TIM3->CCR2 = 1100;
	TIM3->CCR3 = 1100;
}

float MOTORCONTROLLER_PID_Update(
                 float setpoint,
                 float measurement,
                 float dt,
				 int integral,
				 int prevError,
				 int kp,
				 int ki,
				 int kd)
{
    float error;
    float derivative;
    float output;

    error = setpoint - measurement;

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


void MOTORCONTROLLER_setMotorThrottle(MPU6050_t* mpuData){
	float output[9] = {0};
	output[0] = MOTORCONTROLLER_PID_Update((double)ibus_data[0], mpuData->KalmanAngleX, 100, paramPID.integralRoll, paramPID.prevErrorRoll, paramPID.kpRoll, paramPID.kiRoll, paramPID.kdRoll);
	output[1] = MOTORCONTROLLER_PID_Update((double)ibus_data[1], mpuData->KalmanAngleY, 100, paramPID.integralPitch, paramPID.prevErrorPitch, paramPID.kpPitch, paramPID.kiPitch, paramPID.kdPitch);
	output[2] = MOTORCONTROLLER_PID_Update((double)ibus_data[3], (float)mpuData->heading, 100, paramPID.integralYaw, paramPID.prevErrorYaw, paramPID.kpYaw, paramPID.kiYaw, paramPID.kdYaw);

	output[3] = MOTORCONTROLLER_PID_Update(output[0], mpuData->GxKalman, 100, paramPID.integralRollRate, paramPID.prevErrorRollRate, paramPID.kpRollRate, paramPID.kiRollRate, paramPID.kdRollRate);
	output[4] = MOTORCONTROLLER_PID_Update(output[1], mpuData->GyKalman, 100, paramPID.integralPitchRate, paramPID.prevErrorPitchRate, paramPID.kpPitchRate, paramPID.kiPitchRate, paramPID.kdPitchRate);

	uint16_t thrust = ibus_data[2];
	uint16_t roll = map((uint16_t)output[3], 1000, 2000, -300, 300);
	uint16_t pitch = map((uint16_t)output[4], 1000, 2000, -300, 300);
	uint16_t yaw = map((uint16_t)output[5], 1000, 2000, -300, 300);

	motorThrottle[0] = thrust + roll - pitch;
	motorThrottle[1] = thrust - roll - pitch;
	motorThrottle[2] = thrust + pitch;

	TIM3->CCR1 = motorThrottle[0];
	TIM3->CCR2 = motorThrottle[1];
	TIM3->CCR3 = motorThrottle[2];

}





