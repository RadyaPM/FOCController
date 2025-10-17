/*
 * PID.h
 *
 *  Created on: Jun 5, 2025
 *      Author: ASUS
 */

#ifndef INC_PID_H_
#define INC_PID_H_

#include "stm32g4xx_hal.h"
#include "stm32g431xx.h"
#include "arm_math.h"
#include "math.h"

#define WINDOW 600
#define constrain(amt, low, high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))

typedef struct{
	float32_t Data[WINDOW];
	float32_t Sum;
	uint16_t Winptr;
}FloatMAF;

float PID(float in, float out, float sp, float kp, float ki, float kd, float *integral, float *perr, float minout, float maxout);
void MAFinit(FloatMAF* Filter);
float32_t FilterComp(float32_t newdata, FloatMAF* Filter);

#endif /* INC_PID_H_ */
