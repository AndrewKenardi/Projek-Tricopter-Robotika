/*
 * BMP280.h
 *
 *  Created on: Sep 21, 2024
 *      Author: medam
 */

#ifndef INC_BMP280_H_
#define INC_BMP280_H_

// BMP280 Register Addresses
#define BMP280_REG_CHIPID     0xD0
#define BMP280_REG_RESET      0xE0
#define BMP280_REG_STATUS     0xF3
#define BMP280_REG_CTRL_MEAS  0xF4
#define BMP280_REG_CONFIG     0xF5
#define BMP280_REG_PRESS_MSB  0xF7
#define BMP280_REG_PRESS_LSB  0xF8
#define BMP280_REG_PRESS_XLSB 0xF9
#define BMP280_REG_TEMP_MSB   0xFA
#define BMP280_REG_TEMP_LSB   0xFB
#define BMP280_REG_TEMP_XLSB  0xFC
#define SEA_LEVEL_PRESSURE 1013

// BMP280 Chip ID
#define BMP280_CHIPID         0x58

// BMP280 Reset Command
#define BMP280_SOFT_RESET_CMD 0xB6


#include "stm32f4xx_hal.h"
#include "main.h"


// Communication Modes
typedef enum {
    BMP280_MODE_I2C,
    BMP280_MODE_SPI
} bmp280_mode_t;

// Sensor Operating Modes
typedef enum {
    BMP280_MODE_SLEEP = 0x00,
    BMP280_MODE_FORCED = 0x01,
    BMP280_MODE_NORMAL = 0x03
} bmp280_operating_mode_t;

// Oversampling Settings
typedef enum {
    BMP280_OSAMPLE_1 = 0x01,
    BMP280_OSAMPLE_2 = 0x02,
    BMP280_OSAMPLE_4 = 0x03,
    BMP280_OSAMPLE_8 = 0x04,
    BMP280_OSAMPLE_16 = 0x05
} bmp280_oversampling_t;

// Standby Time
typedef enum {
    BMP280_STANDBY_0_5_MS = 0x00,
    BMP280_STANDBY_10_MS = 0x01,
    BMP280_STANDBY_20_MS = 0x02,
    BMP280_STANDBY_62_5_MS = 0x03,
    BMP280_STANDBY_125_MS = 0x04,
    BMP280_STANDBY_250_MS = 0x05,
    BMP280_STANDBY_500_MS = 0x06,
    BMP280_STANDBY_1000_MS = 0x07
} bmp280_standby_time_t;

// Filter Settings
typedef enum {
    BMP280_FILTER_OFF = 0x00,
    BMP280_FILTER_2 = 0x01,
    BMP280_FILTER_4 = 0x02,
    BMP280_FILTER_8 = 0x03,
    BMP280_FILTER_16 = 0x04
} bmp280_filter_t;

// BMP280 Structure
typedef struct {
    I2C_HandleTypeDef *hi2c;   ///< I2C Handle
    GPIO_TypeDef* cs_port;     ///< SPI Chip Select Port
    uint16_t cs_pin;           ///< SPI Chip Select Pin
    bmp280_mode_t comm_mode;   ///< Communication mode: I2C or SPI
    uint8_t address;           ///< I2C address (default 0x76)
    // Calibration Data
    float dig_T1;
    float dig_T2;
    float dig_T3;
    float dig_P1;
    float dig_P2;
    float dig_P3;
    float dig_P4;
    float dig_P5;
    float dig_P6;
    float dig_P7;
    float dig_P8;
    float dig_P9;

    float temp;
    float press;
    float alt;

    float T_fine;
} bmp280_t;

// Function Prototypes

/**
 * @brief Initialize the BMP280 sensor
 * @param bmp Pointer to bmp280_t structure
 * @return HAL status
 */
HAL_StatusTypeDef bmp280_init(bmp280_t *bmp);

/**
 * @brief Read raw temperature and pressure data
 * @param bmp Pointer to bmp280_t structure
 * @param temperature_raw Pointer to store raw temperature
 * @param pressure_raw Pointer to store raw pressure
 * @return HAL status
 */
float bmp280_read_all(bmp280_t *bmp, uint8_t* data);

/**
 * @brief Calculate actual temperature from raw data
 * @param bmp Pointer to bmp280_t structure
 * @param temperature_raw Raw temperature data
 * @return Temperature in °C
 */


/**
 * @brief Set sensor configuration
 * @param bmp Pointer to bmp280_t structure
 * @param mode Operating mode
 * @param osrs_t Temperature oversampling
 * @param osrs_p Pressure oversampling
 * @param filter Filter setting
 * @param standby Standby time
 * @return HAL status
 */
HAL_StatusTypeDef bmp280_set_configuration(bmp280_t *bmp, bmp280_operating_mode_t mode,
                                           bmp280_oversampling_t osrs_t, bmp280_oversampling_t osrs_p,
                                           bmp280_filter_t filter, bmp280_standby_time_t standby);

/**
 * @brief Soft reset the BMP280 sensor
 * @param bmp Pointer to bmp280_t structure
 * @return HAL status
 */
HAL_StatusTypeDef bmp280_soft_reset(bmp280_t *bmp);


#endif /* INC_BMP280_H_ */
