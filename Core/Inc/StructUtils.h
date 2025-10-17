/*
 * StructUtils.h
 *
 *  Created on: Jun 15, 2025
 *      Author: ASUS
 */

#ifndef INC_STRUCTUTILS_H_
#define INC_STRUCTUTILS_H_

#include "3PhPWM.h"
#include "mymain.h"
#include "HallSensor.h"
#include "PhaseClasses.h"

#define ONE_OVER_SQRT3	(0.57735026919)
#define TWO_OVER_SQRT3	(2.0f*0.57735026919)
#define SQRT3_OVER_2 	(0.86602540378)

typedef struct{
	HallSensors* MotorHall;
	Vector3 ABCCurrents;
	Vector2 AlphaBetaCurrents;
	Vector2 DQCurrents;
}Motor;

typedef struct{
	tripwm* InverterSwitches;
	Vector2 DQVoltages;
	Vector2 AlphaBetaVoltages;
}Inverter;

void MotorInit(Motor* MotorStruct, HallSensors* MotHall);
void InverterInit(Inverter* InverterStruct, tripwm* Switches);
void MotorCurrents(Motor* MotorStruct);
void truncateint(int *num, int min, int max);
void SVPWM(float32_t alpha, float32_t beta, float max_mod, uint16_t PWMFull, int* tAout, int* tBout, int* tCout, int* svmSector);
Vector2 ClarkeTransform(Vector3 ABCCurrents);
Vector2 ParkTransform(Vector2 ABCurrents, float sine, float cosine);
Vector2 InversePark(Vector2 DQVolts, float sine, float cosine);

float mapinttofloat(int var, int minfrom, int maxfrom, float minto, float maxto);

#endif /* INC_STRUCTUTILS_H_ */
