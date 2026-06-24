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

typedef struct {
	float kpRoll, kiRoll, kdRoll, prevErrorRoll, integralRoll;

	float kpPitch, kiPitch, kdPitch, prevErrorPitch, integralPitch;

	// Yaw ANGLE - disisakan untuk fitur heading-hold opsional di masa depan
	// (saat stick yaw di tengah). Tidak dipakai di kalkulasi sekarang.
	float kpYaw, kiYaw, kdYaw, prevErrorYaw, integralYaw;

	// Yaw RATE - dipakai sekarang, langsung dari stick
	float kpYawRate, kiYawRate, kdYawRate, prevErrorYawRate, integralYawRate;

	float headingTarget;
}paramPID_t;


void MOTORCONTROLLER_motorInit();

/* Menghitung taux, tauy, tauz SEKALIGUS dalam satu pemanggilan -- tidak
 * perlu panggil fungsi PID terpisah per sumbu lagi.
 *   - Roll & Pitch : P+I pada error sudut, damping derivative-on-measurement
 *                     langsung dari gyro (p_gyro/q_gyro), BUKAN dari error.
 *   - Yaw          : PID penuh pada error RATE (r_des vs r_gyro).
 * pid HARUS pointer ke struct yang persisten antar pemanggilan (mis.
 * &paramPID global) supaya integral & prevError benar-benar tersimpan. */
void MOTORCONTROLLER_calculateAttitudePID(
    float phi_des, float theta_des, float r_des,
    float phi_act, float theta_act,
    float p_gyro, float q_gyro, float r_gyro,
    paramPID_t *pid, float dt,
    float *taux, float *tauy, float *tauz);

float mapu(uint16_t x, uint16_t in_min, uint16_t in_max, float out_min, float out_max);
float mapf(float x,
           float in_min,
           float in_max,
           float out_min,
           float out_max);
void MOTORCONTROLLER_setMotorThrottle(MPU6050_t* mpuData, uint16_t* ibusData);

#endif
