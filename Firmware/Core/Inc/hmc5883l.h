#ifndef INC_HMC5833L_H_
#define INC_HMC5833L_H_

#include "stm32f4xx_hal.h"

#define CONFIG_A_REG  0x00 	//RW
#define CONFIG_B_REG  0x01 	//RW
#define MODE_REG 	  0x02	//RW
#define OUT_X_MSB_REG 0x03	//R
#define OUT_X_LSB_REG 0x04	//R
#define OUT_Z_MSB_REG 0x05	//R
#define OUT_Z_LSB_REG 0x06	//R
#define OUT_Y_MSB_REG 0x07	//R
#define OUT_Y_LSB_REG 0x08	//R
#define STAT_REG 	  0x09	//R
#define ID_A_REG	  0x10	//R
#define ID_B_REG 	  0x11  //R
#define ID_C_REG	  0x12  //R






#endif
