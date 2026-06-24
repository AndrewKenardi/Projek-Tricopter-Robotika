#include <sys/_stdint.h>
#include <math.h>
#include "motorController.h"
#include "ibus.h"

extern int ibus_data[6];
extern paramPID_t paramPID;
extern MPU6050_t MPU6050;
extern int motorThrottle[3];

#define YAW_CENTER 1500
#define YAW_DEADBAND 50

bool yawHoldActive = false;
double timerPID = 0;

const float kt = 1.42e-6f;
const float kd = 2e-8f;
const float l0 = 0.15f;
const float l1 = l0 * 0.866f;
const float l2 = l0 * 0.5f;
float dt = 0.0015f;
float mt = 0.479f;
float g  = 9.81f;

// Batas yaw rate yang bisa dikomando dari stick (rad/s)
const float max_yaw_rate = 150.0f * (float)M_PI / 180.0f;   // ~150 deg/s

/*CH1: M1, CH2: M2, CH3: M3, CH4: SERVO */
/*Ibus Data 0:Roll; 1:Pitch; 2: Throttle; 3: Yaw; 4: isArmed  */

float mapu(uint16_t x, uint16_t in_min, uint16_t in_max, float out_min, float out_max) {
	return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

float mapf(float x, float in_min, float in_max, float out_min, float out_max) {
	return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

/*Inisialisasi PWM Motor dan Servo, 50Hz */
void MOTORCONTROLLER_motorInit() {
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

	TIM3->CCR1 = 1000;
	TIM3->CCR2 = 1000;
	TIM3->CCR3 = 1000;
	TIM3->CCR4 = 1000;

	paramPID.kpRoll = 0.3f;  paramPID.kiRoll = 0.03f;  paramPID.kdRoll = 0.042f;
	paramPID.kpPitch = 0.3f; paramPID.kiPitch = 0.03f; paramPID.kdPitch = 0.042f;

	// Yaw ANGLE (disisakan untuk heading-hold opsional, tidak dipakai sekarang)
	paramPID.kpYaw = 0.5f; paramPID.kiYaw = 0.05f; paramPID.kdYaw = 0.07f;
	paramPID.integralYaw = 0.0f; paramPID.prevErrorYaw = 0.0f;

	// Yaw RATE (dipakai sekarang, langsung dari stick)
	paramPID.kpYawRate = 0.0459f;
	paramPID.kiYawRate = 0.00459f;
	paramPID.kdYawRate = 0.0f;     // mulai dari 0, gyro rate noise jangan dideferensiasi dulu
	paramPID.integralYawRate = 0.0f;
	paramPID.prevErrorYawRate = 0.0f;

	paramPID.integralRoll = 0.0f;  paramPID.prevErrorRoll = 0.0f;
	paramPID.integralPitch = 0.0f; paramPID.prevErrorPitch = 0.0f;
}

float MOTORCONTROLLER_PID_Update(float setpoint, float measurement, float dt,
        calculatePidState_t axis, paramPID_t *pid, bool yawClc) {

    float kp, ki, kd;
    float *integral, *prevError;

    switch (axis) {
        case clcRoll:
            kp = pid->kpRoll; ki = pid->kiRoll; kd = pid->kdRoll;
            integral = &pid->integralRoll; prevError = &pid->prevErrorRoll;
            break;
        case clcPitch:
            kp = pid->kpPitch; ki = pid->kiPitch; kd = pid->kdPitch;
            integral = &pid->integralPitch; prevError = &pid->prevErrorPitch;
            break;
        case clcYaw:
            kp = pid->kpYaw; ki = pid->kiYaw; kd = pid->kdYaw;
            integral = &pid->integralYaw; prevError = &pid->prevErrorYaw;
            break;
        case clcYawRate:
            kp = pid->kpYawRate; ki = pid->kiYawRate; kd = pid->kdYawRate;
            integral = &pid->integralYawRate; prevError = &pid->prevErrorYawRate;
            break;
        default:
            // clcRollRate/clcPitchRate belum dipakai di arsitektur ini
            return 0.0f;
    }

    float error = setpoint - measurement;

    if (yawClc) {
        // Hanya relevan untuk perbandingan SUDUT absolut (heading-hold).
        // Tidak dipakai untuk yaw RATE karena rate tidak pernah wraparound.
        while (error > M_PI)  error -= 2.0f * M_PI;
        while (error < -M_PI) error += 2.0f * M_PI;
    }

    *integral += error * dt;

    // Anti-windup sederhana
    if (*integral > 5.0f)  *integral = 5.0f;
    if (*integral < -5.0f) *integral = -5.0f;

    float derivative = (error - (*prevError)) / dt;
    float output = (kp * error) + (ki * (*integral)) + (kd * derivative);

    *prevError = error;
    return output;
}

void MOTORCONTROLLER_setMotorThrottle(MPU6050_t *mpuData, uint16_t *ibusData) {

    // ============================================================
    //  1. REMOTE -> SETPOINT (Roll/Pitch = ANGLE, Yaw = RATE)
    // ============================================================
    float max_tilt_rad = 20.0f * (M_PI / 180.0f);

    float phi_des   = mapu(ibusData[0], 1000, 2000, -max_tilt_rad, max_tilt_rad);
    float theta_des = mapu(ibusData[1], 1000, 2000, -max_tilt_rad, max_tilt_rad);

    // Yaw: stick -> SETPOINT RATE (rad/s), bukan sudut absolut lagi
    float r_des = mapu(ibusData[3], 1000, 2000, -max_yaw_rate, max_yaw_rate);

    float hover_thrust = mt * g;
    float Fz_des = mapu(ibusData[2], 1000, 2000, -hover_thrust, hover_thrust);

    // ============================================================
    //  2. ATTITUDE / RATE CONTROL LOOP
    // ============================================================
    float phi_aktual   = mpuData->KalmanAngleX * (M_PI / 180.0f);
    float theta_aktual = mpuData->KalmanAngleY * (M_PI / 180.0f);

    float p_gyro = mpuData->Gx * (M_PI / 180.0f);
    float q_gyro = mpuData->Gy * (M_PI / 180.0f);
    float r_gyro = mpuData->Gz * (M_PI / 180.0f);

    // Torsi Roll (taux) - angle PID + damping manual dari gyro
    float taux = MOTORCONTROLLER_PID_Update(phi_des, phi_aktual, dt, clcRoll, &paramPID, false);
    taux -= paramPID.kdRoll * p_gyro;

    // Torsi Pitch (tauy) - angle PID + damping manual dari gyro
    float tauy = MOTORCONTROLLER_PID_Update(theta_des, theta_aktual, dt, clcPitch, &paramPID, false);
    tauy -= paramPID.kdPitch * q_gyro;

    // Torsi Yaw (tauz) - RATE PID langsung, r_des vs r_gyro
    // (tidak perlu damping manual tambahan lagi -- itu sudah jadi tugas
    //  Kd di dalam loop rate ini sendiri, kalau nanti diperlukan)
    float tauz = MOTORCONTROLLER_PID_Update(r_des, r_gyro, dt, clcYawRate, &paramPID, false);

    // ============================================================
    //  3. CONTROL ALLOCATION & MIXER MATRIX
    // ============================================================
    float uz_mixer = -(hover_thrust + Fz_des);

    float Omega1 = -l0/(2*kt*(l0+l2))*uz_mixer - 1/(2*l1*kt)*taux + l0/(2*kt*(l0+l2))*tauy;
    float Omega2 = -l0/(2*kt*(l0+l2))*uz_mixer + 1/(2*l1*kt)*taux + l0/(2*kt*(l0+l2))*tauy;
    float Omega3 = -l2/(kt*(l0+l2))*uz_mixer - 1/(kt*(l0+l2))*tauy;
    float Omega4 = -kd/(kt*kt*l0)*uz_mixer + 1/kt*tauz;

    if (Omega1 < 0.0f) Omega1 = 0.0f;
    if (Omega2 < 0.0f) Omega2 = 0.0f;

    float w1 = sqrtf(Omega1);
    float w2 = sqrtf(Omega2);
    float w3 = powf((Omega3*Omega3 + Omega4*Omega4), 0.25f);
    float alpha = atan2f(Omega4, Omega3);

    // ---- MAPPING PWM REGISTER STM32 ----
    int pwm_m1 = 1000 + (int)(w1 * 0.4163f);
    int pwm_m2 = 1000 + (int)(w2 * 0.4163f);
    int pwm_m3 = 1000 + (int)(w3 * 0.4163f);
    int pwm_servo = 1500 + (int)(alpha * 764.8f);

    TIM3->CCR1 = (pwm_m1 > 2000) ? 2000 : ((pwm_m1 < 1000) ? 1000 : pwm_m1);
    TIM3->CCR2 = (pwm_m2 > 2000) ? 2000 : ((pwm_m2 < 1000) ? 1000 : pwm_m2);
    TIM3->CCR3 = (pwm_m3 > 2000) ? 2000 : ((pwm_m3 < 1000) ? 1000 : pwm_m3);
    TIM2->CCR1 = (pwm_servo > 1900) ? 1900 : ((pwm_servo < 1100) ? 1100 : pwm_servo);
}
