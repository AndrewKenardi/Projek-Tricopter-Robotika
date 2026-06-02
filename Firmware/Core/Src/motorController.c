#include "motorController.h"



/*CH1: M1, CH2: M2, CH3: M3, CH4: SERVO */
/*Ibus Data 0:Roll; 1:Pitch; 2: Throttle; 3: Yaw; 4: isArmed  */

extern uint16_t motorThrottle[5];
extern MPU6050_t MPU6050;
extern paramPID_t paramPID;
extern calculatePidState_t calculatePidState;
extern uint16_t ibusData[6];

float map(uint16_t x, int in_min, int in_max, int out_min, int out_max) {
    return (x - in_min) * (out_max - out_min) /
           (in_max - in_min) + out_min;
}


/*Inisialisasi PWM Motor dan Servo, 50Hz */
void MOTORCONTROLLER_motorInit(){
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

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
        kp * error +
        ki * integral +
        kd * derivative;

    prevError = error;

    return output;
}


float MOTORCONTROLLER_ClcPID(MPU6050_t* mpuData){
	float output;
	switch(calculatePidState){
	case clcRoll:
		output = MOTORCONTROLLER_PID_Update((float)ibusData[0], (float)MPU6050.KalmanAngleX, 100, paramPID.integralRoll, paramPID.prevErrorRoll, paramPID.kpRoll, paramPID.kiRoll, paramPID.kdRoll);
		break;

	case clcPitch:
		output = MOTORCONTROLLER_PID_Update((float)ibusData[1], (float)MPU6050.KalmanAngleY, 100, paramPID.integralPitch, paramPID.prevErrorPitch, paramPID.kpPitch, paramPID.kiPitch, paramPID.kdPitch);
		break;

	case clcYaw:
		output = MOTORCONTROLLER_PID_Update((float)ibusData[3], (float)MPU6050.KalmanAngleY, 100, paramPID.integralYaw, paramPID.prevErrorYaw, paramPID.kpYaw, paramPID.kiYaw, paramPID.kdYaw);
		break;

//	case clcRollRate:
//		output = MOTORCONTROLLER_PID_Update(output, (float)MPU6050., 100, paramPID.integralYaw, paramPID.prevErrorYaw, paramPID.kpYaw, paramPID.kiYaw, paramPID.kdYaw);

	}


}


void MOTORCONTROLLER_setMotorThrottle(uint16_t* ibusData){

    TIM3->CCR1 = ibusData[2];
    TIM3->CCR2 = ibusData[2];
    TIM3->CCR3 = ibusData[2];
	return;
}


/*Set throttle yang diperlukan */
//void throttleControl(uint16_t* ibusData){
//
//	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, ibusData[3]);
//}

