/*
 * mpu6050.h
 *
 *  Created on: Nov 13, 2019
 *      Author: Bulanov Konstantin
 */

#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_



#include "main.h"


#define RAD_TO_DEG 57.295779513082320876798154814105

#define WHO_AM_I_REG 0x75
#define PWR_MGMT_1_REG 0x6B
#define SMPLRT_DIV_REG 0x19
#define ACCEL_CONFIG_REG 0x1C
#define ACCEL_XOUT_H_REG 0x3B
#define TEMP_OUT_H_REG 0x41
#define GYRO_CONFIG_REG 0x1B
#define GYRO_XOUT_H_REG 0x43
#define INT_ENABLE 0x38
#define INT_STATUS 0x3A

// Setup MPU6050
#define MPU6050_ADDR 0xD0

// MPU6050 structure
typedef struct __attribute__((packed))
{
	uint8_t header;
    float Ax;
    float Ay;
    float Az;

    float Gx;
    float Gy;
    float Gz;

    float KalmanAngleX;
    float KalmanAngleY;

    float GxKalman;
    float GyKalman;

//    float Axe;
//    float Aye;
//    float Aze;
//
//    float Vxe;
//    float Vye;
//    float Vze;

//    float Xe;
//    float Ye;
//    float Ze;

    float heading;
    float alt;

    float gxBias;
    float gyBias;
    float gzBias;

    int16_t Accel_X_RAW;
    int16_t Accel_Y_RAW;
    int16_t Accel_Z_RAW;

    int16_t Gyro_X_RAW;
    int16_t Gyro_Y_RAW;
    int16_t Gyro_Z_RAW;

    float Temperature;

    double KalmanAngleXPrev;
    double KalmanAngleYPrev;

} MPU6050_t;

// Kalman structure
typedef struct
{
    float Q_angle;
    float Q_bias;
    float R_measure;
    float angle;
    float bias;
    float P[2][2];
} Kalman_t;

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c1);

void MPU6050_Read_Accel(I2C_HandleTypeDef *hi2c1, MPU6050_t *DataStruct);

void MPU6050_Read_Gyro(I2C_HandleTypeDef *hi2c1, MPU6050_t *DataStruct);

void MPU6050_Read_Temp(I2C_HandleTypeDef *hi2c1, MPU6050_t *DataStruct);

void MPU6050_Read_All(I2C_HandleTypeDef *hi2c1, MPU6050_t *DataStruct, uint8_t* Rec_Data);

void MPU6050_Data_Process(MPU6050_t * DataStruct);

float Kalman_getAngle(Kalman_t *Kalman, float newAngle, float newRate, float dt);

void MPU6050_bodyToEarth(MPU6050_t* MPU6050);

void MPU6050_Calibration();
#endif /* INC_GY521_H_ */
