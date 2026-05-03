
/*
 * Include Files
 *
 */
#if defined(MATLAB_MEX_FILE)
#include "tmwtypes.h"
#include "simstruc_types.h"
#else
#define SIMPLIFIED_RTWTYPES_COMPATIBILITY
#include "rtwtypes.h"
#undef SIMPLIFIED_RTWTYPES_COMPATIBILITY
#endif



/* %%%-SFUNWIZ_wrapper_includes_Changes_BEGIN --- EDIT HERE TO _END */
#include <math.h>
/* %%%-SFUNWIZ_wrapper_includes_Changes_END --- EDIT HERE TO _BEGIN */
#define u_width 1
#define u_1_width 1
#define u_2_width 1
#define y_width 1
#define y_1_width 1

/*
 * Create external references here.  
 *
 */
/* %%%-SFUNWIZ_wrapper_externs_Changes_BEGIN --- EDIT HERE TO _END */
/* extern double func(double a); */
/* %%%-SFUNWIZ_wrapper_externs_Changes_END --- EDIT HERE TO _BEGIN */

/*
 * Start function
 *
 */
extern "C" void rollPitchAccel_Start_wrapper(void);

void rollPitchAccel_Start_wrapper(void)
{
/* %%%-SFUNWIZ_wrapper_Start_Changes_BEGIN --- EDIT HERE TO _END */
/*

 */
/* %%%-SFUNWIZ_wrapper_Start_Changes_END --- EDIT HERE TO _BEGIN */
}
/*
 * Output function
 *
 */
extern "C" void rollPitchAccel_Outputs_wrapper(const real_T *Ay,
			const real_T *Ax,
			const real_T *Az,
			real_T *rollAccel,
			real_T *pitchAccel);

void rollPitchAccel_Outputs_wrapper(const real_T *Ay,
			const real_T *Ax,
			const real_T *Az,
			real_T *rollAccel,
			real_T *pitchAccel)
{
/* %%%-SFUNWIZ_wrapper_Outputs_Changes_BEGIN --- EDIT HERE TO _END */
// ambil nilai dari pointer
double ax = Ax[0];
double ay = Ay[0];
double az = Az[0];

// hitung roll dan pitch
double roll  = atan2(ay, sqrt(ax*ax + az*az));
double pitch = atan2(-ax, sqrt(ay*ay + az*az));

// output ke Simulink
rollAccel[0]  = roll;
pitchAccel[0] = pitch;
/* %%%-SFUNWIZ_wrapper_Outputs_Changes_END --- EDIT HERE TO _BEGIN */
}


