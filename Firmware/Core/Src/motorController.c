#include "motorController.h"




/*CH1: M1, CH2: M2, CH3: M3, CH4: SERVO */

/*Inisialisasi PWM Motor dan Servo, 50Hz */
void motorInit(){
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
}

void clcThrottle(){
	return;
}


/*Set throttle yang diperlukan */
void throttleControl(uint8_t th1, uint8_t th2, uint8_t th3, uint8_t tilt){
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, th1);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, th2);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, th2);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, tilt);
}

