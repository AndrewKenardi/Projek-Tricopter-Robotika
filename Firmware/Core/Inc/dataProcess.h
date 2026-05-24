#ifndef INC_DATAPROCESS_H_
#define INC_DATAPROCESS_H_

#include "main.h"
#include "MPU6050.h"

extern float vEarth[3];
extern float pos[3];
extern float angle[3];
extern float wEarth[3];
extern float vBody[3];
extern int dt;


void DATAPROCESS_body2Earth(MPU6050_t *data, float *angle);

#endif
