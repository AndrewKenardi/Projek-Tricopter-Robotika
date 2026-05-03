#include "dataProcess.h"
#include <stdio.h>
#include <math.h>


//DALAM RADIAN!

float body2Earth(MPU6050_t *data, float *angle){
	float maclaurinAngle[] = {0,0,0};
	for(int i = 0; i<3; i++){
		maclaurinAngle[i] = 1-(angle[i]*angle[i]/2);
	}

	float tanTheta = angle[1]/maclaurinAngle[1];
	//Gyro
	float rollDot = p+(tanTheta*angle[0]*q)+tanTheta*maclaurinAngle[0]*r;
	float pitchDot = q*maclaurinAngle[0]-r*angle[0];
	float yawDot = (q*angle[0]+r*maclaurinAngle[0])/maclaurinAngle[1];

	angle[0] = rollDot * dt + angle[0];
	angle[1] = pitchDot * dt + angle[1];
	angle[2] = yawDot * dt + angle[2];

	//Accelerometer
	float vBody[] = {Ax*dt + vBody[0],
					 Ay*dt + vBody[1],
					 Az*dt + vBody[2]};

	float vEarth[] = {maclaurinAngle[0]*maclaurinAngle[2]*u-maclaurinAngle[1]*angle[2]*v+angle[1]*w,
					  (angle[0]*angle[1]*maclaurinAngle[2]+maclaurinAngle[1]*angle[2])*u+(-1*angle[0]*angle[1]*angle[2]+maclaurinAngle[0]*maclaurinAngle[2]*v-angle[0]*maclaurinAngle[1]*w),
					  (-1*maclaurinAngle[0]*angle[1]*maclaurinAngle[2]+angle[0]*angle[2])*u+(maclaurinAngle[0]*angle[1]*angle[2]+angle[0]*maclaurinAngle[2])*v+maclaurinAngle[0]*maclaurinAngle[1]*w
						};

	float pos[] = {vEarth[0]*dt + pos[0],
				   vEarth[1]*dt + pos[1],
				   vEarth[2]*dt + pos[2]
				   };
	return 0;


}




