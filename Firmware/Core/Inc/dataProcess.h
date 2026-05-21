#ifndef INC_DATAPROCESS_H_
#define INC_DATAPROCESS_H_

#include "main.h"
#include "MPU6050.h"

#define dt 0.1
#define p data->Gx
#define q data->Gy
#define r data->Gz
#define Ax data->Ax
#define Ay data->Ay
#define Az data->Az
#define u vBody[0]
#define v vBody[1]
#define w vBody[2]

float body2Earth(MPU6050_t *data, float *angle);

#endif
