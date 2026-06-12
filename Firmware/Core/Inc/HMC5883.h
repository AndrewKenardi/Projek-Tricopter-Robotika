#ifndef INC_HMC5883_H
#define INC_HMC5883_H

#include "main.h"
#include "stm32f4xx_hal.h" // Sesuaikan jika kamu tidak pakai F4 (misal stm32f1xx_hal.h)

// Alamat I2C QMC5883P (0x2C). Di HAL STM32 harus digeser ke kiri 1 bit (0x2C << 1 = 0x58)
#define QMC5883P_I2C_ADDR       (0x2C << 1)

// Register Kontrol & Status
#define QMC_REG_DATA_X_LSB      0x01
#define QMC_REG_STATUS          0x09
#define QMC_REG_MODE            0x0A
#define QMC_REG_CONFIG          0x0B

// Struct untuk menampung data sensor agar rapi
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} QMC5883P_Data_t;

// Prototype Fungsi Library
HAL_StatusTypeDef QMC5883P_Init(I2C_HandleTypeDef *hi2c);
float QMC5883P_ReadHeading(I2C_HandleTypeDef *hi2c, QMC5883P_Data_t *data, uint8_t* raw_buffer);

//
//extern I2C_HandleTypeDef hi2c1;
//extern float test[3];
//
//#define HMC5883L_ADDRESS (0x2C << 1)
//
//#define STATUS_REGISTER 0x09
//#define CONTROL_REGISTER1 0x0A
//#define CONTROL_REGISTER2 0x0B
//
//#define Data_Output_X_MSB 0x02
//#define Data_Output_X_LSB 0x01
//#define Data_Output_Z_MSB 0x06
//#define Data_Output_Z_LSB 0x05
//#define Data_Output_Y_MSB 0x04
//#define Data_Output_Y_LSB 0x03
//
//#define COMPASS_SAMPLE8 0x00 // 1-average(Default)
//#define COMPASS_SAMPLE4 0x10 // 2-average
//#define COMPASS_SAMPLE2 0x20 // 4-average
//#define COMPASS_SAMPLE1 0x30 // 8-average
//
//#define COMPASS_DATA_RATE10 0x00
//#define COMPASS_DATA_RATE50 0x04
//#define COMPASS_DATA_RATE100 0x08
//#define COMPASS_DATA_RATE200 0x0C
//
//#define COMPASS_MEASURE_NORMAL   0x00 // Normal measurement configuration (Default)
//#define COMPASS_MEASURE_POSITIVE 0x01 // Positive bias configuration for X, Y, and Z axes.
//#define COMPASS_MEASURE_NEGATIVE 0x02 // Negative bias configuration for X, Y and Z axes.
//
//#define COMPASS_SCALE_30  0x00  //0.88 Ga
//#define COMPASS_SCALE_12  0x04 //1.3 Ga (Default)
//#define COMPASS_SCALE_08  0x08 //1.9 Ga
//#define COMPASS_SCALE_02  0x0C //1.9 Ga
//
//#define COMPASS_SUSPEND    0x00  //Continuous-Measurement Mode.
//#define COMPASS_NORMAL     0x01  //Single-Measurement Mode (Default).
//#define COMPASS_SINGLE     0x02  //Idle Mode. Device is placed in idle mode
//#define COMPASS_CONTINUOUS 0x03
//
void HMC5883_SetDeclination( int declination_degs , int declination_mins, char declination_dir);
//void HMC5883_SetSamplingMode(I2C_HandleTypeDef* hi2c, uint16_t measure1, uint16_t measure2 , uint16_t rate, uint16_t mode);
//void HMC5883_SetScaleMode(I2C_HandleTypeDef* hi2c, uint8_t ScaleMode);
//uint16_t HMC5883_CompasReadAxis(I2C_HandleTypeDef* hi2c, uint16_t register);
//float HMC5883_GetMeasurement(I2C_HandleTypeDef* hi2c);
//float HMC5883_CompasRead6Axis(I2C_HandleTypeDef* hi2c);
//float HMC5883_Compensate(float compass_X, float compass_Y, float compass_Z, float pitch, float roll);
//void HMC5883_Init(I2C_HandleTypeDef* hi2c);
#endif
