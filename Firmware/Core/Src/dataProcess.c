#include "dataProcess.h"

#define dt 0.001
#define p data->Gx
#define q data->Gy
#define r data->Gz
#define Ax data->Ax
#define Ay data->Ay
#define Az data->Az
#define u vBody[0]
#define v vBody[1]
#define w vBody[2]

//DALAM RADIAN!


void DATAPROCESS_body2Earth(MPU6050_t *data, float *angle){
	float maclaurinAngle[] = {0,0,0};
	for(int i = 0; i<3; i++){
		maclaurinAngle[i] = 1-(angle[i]*angle[i]/2);
	}

	float tanTheta = angle[1]/maclaurinAngle[1];
	//Gyro
	wEarth[0] = p+(tanTheta*angle[0]*q)+tanTheta*maclaurinAngle[0]*r;
	wEarth[1] = q*maclaurinAngle[0]-r*angle[0];
	wEarth[2] = (q*angle[0]+r*maclaurinAngle[0])/maclaurinAngle[1];

	angle[0] = wEarth[0] * dt + angle[0];
	angle[1] = wEarth[1] * dt + angle[1];
	angle[2] = wEarth[2] * dt + angle[2];

	//Accelerometer
	vBody[0] = Ax*dt + vBody[0];
	vBody[1] = Ay*dt + vBody[1];
	vBody[2] = Az*dt + vBody[2];

	vEarth[0] = maclaurinAngle[0]*maclaurinAngle[2]*u-maclaurinAngle[1]*angle[2]*v+angle[1]*w;
	vEarth[1] = (angle[0]*angle[1]*maclaurinAngle[2]+maclaurinAngle[1]*angle[2])*u+(-1*angle[0]*angle[1]*angle[2]+maclaurinAngle[0]*maclaurinAngle[2]*v-angle[0]*maclaurinAngle[1]*w);
	vEarth[2] = (-1*maclaurinAngle[0]*angle[1]*maclaurinAngle[2]+angle[0]*angle[2])*u+(maclaurinAngle[0]*angle[1]*angle[2]+angle[0]*maclaurinAngle[2])*v+maclaurinAngle[0]*maclaurinAngle[1]*w;

	pos[0] = vEarth[0]*dt + pos[0];
	pos[1] = vEarth[1]*dt + pos[1];
	pos[2] = vEarth[2]*dt + pos[2];

	return;
}




