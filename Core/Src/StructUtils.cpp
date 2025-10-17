/*
 * StructUtils.cpp
 *
 *  Created on: Jun 15, 2025
 *      Author: ASUS
 */

#include "StructUtils.h"

void MotorInit(Motor* MotorStruct, HallSensors* MotHall)
{
	MotorStruct->MotorHall = MotHall;
	MotorStruct->MotorHall->init();
	MotorStruct->ABCCurrents.a = 0;
	MotorStruct->ABCCurrents.b = 0;
	MotorStruct->ABCCurrents.c = 0;
	MotorStruct->AlphaBetaCurrents.a = 0;
	MotorStruct->AlphaBetaCurrents.b = 0;
	MotorStruct->DQCurrents.a = 0;
	MotorStruct->DQCurrents.b = 0;
}

void InverterInit(Inverter* InverterStruct, tripwm* Switches)
{
	InverterStruct->InverterSwitches = Switches;
	InverterStruct->InverterSwitches->init();
	InverterStruct->AlphaBetaVoltages.a = 0;
	InverterStruct->AlphaBetaVoltages.b = 0;
	InverterStruct->DQVoltages.a = 0;
	InverterStruct->DQVoltages.b = 0;
}

void MotorCurrents(Motor* MotorStruct)
{

}

void truncateint(int *num, int min, int max){
	if(*num > max){
		*num = max;
	}
	else if(*num < min){
		*num = min;
	}
}

Vector2 ClarkeTransform(Vector3 ABCCurrents){
	Vector2 temp;
	temp.a = ABCCurrents.a;
	temp.b = ONE_OVER_SQRT3 * ABCCurrents.b - ONE_OVER_SQRT3 *ABCCurrents.c;
	return temp;
}

Vector2 ParkTransform(Vector2 ABCurrents, float sine, float cosine){
	Vector2 temp;
	temp.a = (ABCurrents.a * cosine) + (ABCurrents.b * sine);
	temp.b = -(ABCurrents.a * sine) + (ABCurrents.b * cosine);
	return temp;
}

Vector2 InversePark(Vector2 DQVolts, float sine, float cosine){
	Vector2 temp;
	temp.a = (DQVolts.a * cosine) - (DQVolts.b * sine);
	temp.b = (DQVolts.a * sine) + (DQVolts.b * cosine);
	return temp;
}

float mapinttofloat(int var, int minfrom, int maxfrom, float minto, float maxto){
	float perc = (var - minfrom)/(maxfrom - minfrom);
	float res = perc*(maxto - minto) + minto;
	return res;
}

void SVPWM(float32_t alpha, float32_t beta, float max_mod, uint16_t PWMFull, int *tAout, int *tBout, int *tCout, int *svmSector)
{
	uint16_t sect;

	if(beta >= 0.0f){
		if(alpha >= 0.0f){
			//Q1
			if(ONE_OVER_SQRT3 * beta > alpha){
				sect = 2;
			}
			else{
				sect = 1;
			}
		}
		else{
			//Q2
			if(-ONE_OVER_SQRT3 * beta > alpha){
				sect = 3;
			}
			else{
				sect = 2;
			}
		}
	}
	else if(beta < 0.0f){
		if(alpha >= 0.0f){
			//Q4
			if(-ONE_OVER_SQRT3 * beta > alpha){
				sect = 5;
			}
			else{
				sect = 6;
			}
		}
		else{
			//Q3
			if(-ONE_OVER_SQRT3 * beta > alpha){
				sect = 4;
			}
			else{
				sect = 5;
			}
		}
	}

	int tA, tB, tC;

	switch(sect){
	//sector 1-2;
	case 1:{
		int t1 = (alpha - ONE_OVER_SQRT3 * beta) * PWMFull;
		int t2 = (TWO_OVER_SQRT3 * beta) * PWMFull;

		tA = (PWMFull + t1 + t2) / 2;
		tB = tA - t1;
		tC = tB - t2;

		break;
	}
	//sector 2-3
	case 2:{
		int t2 = (alpha + ONE_OVER_SQRT3 * beta) * PWMFull;
		int t3 = (-alpha + ONE_OVER_SQRT3 * beta) * PWMFull;

		tB = (PWMFull + t2 + t3)/2;
		tA = tB - t3;
		tC = tA - t2;

		break;
	}
	//sector 3-4
	case 3:{
		int t3 = (TWO_OVER_SQRT3 * beta) * PWMFull;
		int t4 = (-alpha - ONE_OVER_SQRT3 * beta) * PWMFull;

		tB = (PWMFull + t3 + t4)/2;
		tC = tB - t3;
		tA = tC - t4;

		break;
	}
	//sector 4-5
	case 4:{
		int t4 = (-alpha + ONE_OVER_SQRT3 * beta) * PWMFull;
		int t5 = (-TWO_OVER_SQRT3 * beta) * PWMFull;

		tC = (PWMFull + t4 + t5) / 2;
		tB = tC - t5;
		tA = tB - t4;

		break;
		}
	//sector 5-6
	case 5:{
		int t5 = (-alpha - ONE_OVER_SQRT3 * beta) * PWMFull;
		int t6 = (alpha - ONE_OVER_SQRT3 * beta) * PWMFull;

		tC = (PWMFull + t5 + t6)/2;
		tA = tC - t5;
		tB = tA - t6;

		break;
	}
	//sector 6-1
	case 6:{
		int t6 = (-TWO_OVER_SQRT3 * beta) * PWMFull;
		int t1 = (alpha + ONE_OVER_SQRT3 * beta) * PWMFull;

		tA = (PWMFull + t6 + t1) / 2;
		tC = tA - t1;
		tB = tC - t6;

		break;
	}
	}

	int tMax = PWMFull * (1.0 - (1.0 - max_mod) * 0.5);
	truncateint(&tA, 0.05*PWMFull, tMax);
	truncateint(&tB, 0.05*PWMFull, tMax);
	truncateint(&tC, 0.05*PWMFull, tMax);


	*tAout = PWMFull - tA;
	*tBout = PWMFull - tB;
	*tCout = PWMFull - tC;
	*svmSector = sect;

}
