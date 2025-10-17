/*
 * PID.cpp
 *
 *  Created on: Jun 15, 2025
 *      Author: ASUS
 */

#include "PID.h"

float PID(float in, float out, float sp, float kp, float ki, float kd, float *integral, float *perr, float minout, float maxout){
	float error = sp - in;
	*integral = constrain((ki*((*integral) + error)), minout, maxout);
	float derivative = kd * (error - (*perr));
	out = constrain((error * kp + (*integral) + derivative), minout, maxout);
	*perr = error;
	return out;
}

void MAFinit(FloatMAF* Filter)
{
	Filter->Sum = 0;
	Filter->Winptr = 0;

	for(uint16_t i = 0; i < WINDOW; i++)
	{
		Filter->Data[i] = 0;
	}
}

float32_t FilterComp(float32_t newdata, FloatMAF* Filter)
{
	Filter->Sum += newdata;
	Filter->Sum -= Filter->Data[Filter->Winptr];
	Filter->Data[Filter->Winptr] = newdata;
	if(Filter->Winptr < (WINDOW - 1))
	{
		Filter->Winptr += 1;
	}
	else
	{
		Filter->Winptr = 0;
	}
	return Filter->Sum/WINDOW;
}

