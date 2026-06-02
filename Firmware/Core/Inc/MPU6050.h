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
    double Ax;
    double Ay;
    double Az;

    double Gx;
    double Gy;
    double Gz;

    double KalmanAngleX;
    double KalmanAngleY;

    double GxKalman;
    double GyKalman;

    double Axe;
    double Aye;
    double Aze;

    double Vxe;
    double Vye;
    double Vze;

    double Xe;
    double Ye;
    double Ze;

    float heading;
    float alt;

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
    double Q_angle;
    double Q_bias;
    double R_measure;
    double angle;
    double bias;
    double P[2][2];
} Kalman_t;

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c1);

void MPU6050_Read_Accel(I2C_HandleTypeDef *hi2c1, MPU6050_t *DataStruct);

void MPU6050_Read_Gyro(I2C_HandleTypeDef *hi2c1, MPU6050_t *DataStruct);

void MPU6050_Read_Temp(I2C_HandleTypeDef *hi2c1, MPU6050_t *DataStruct);

void MPU6050_Read_All(I2C_HandleTypeDef *hi2c1, MPU6050_t *DataStruct);

void MPU6050_Data_Process(MPU6050_t * DataStruct);

double Kalman_getAngle(Kalman_t *Kalman, double newAngle, double newRate, double dt);

void MPU6050_bodyToEarth(MPU6050_t* MPU6050);

#endif /* INC_GY521_H_ */
