#include "motorController.h"


/*CH1: M1, CH2: M2, CH3: M3, CH4: SERVO */
/*Ibus Data 0:Roll; 1:Pitch; 2: Throttle; 3: Yaw; 4: isArmed  */

extern uint16_t motorThrottle[5];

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

void MOTORCONTROLLER_setMotorThrottle(uint16_t* ibusData){

	motorThrottle[0] = map(ibusData[0], 1000, 2000, -200, 200);
	motorThrottle[1] = map(ibusData[1], 1000, 2000, -200, 200);
	motorThrottle[3] = map(ibusData[3], 1000, 2000, -200, 200);
    TIM3->CCR1 = 990;
    TIM3->CCR2 = 990;
    TIM3->CCR3 = 990;



	return;
}


/*Set throttle yang diperlukan */
//void throttleControl(uint16_t* ibusData){
//
//	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, ibusData[3]);
//}

