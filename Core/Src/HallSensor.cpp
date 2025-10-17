/*
 * HallSensor.cpp
 *
 *  Created on: Dec 31, 2024
 *      Author: ASUS
 */

/*
 * IMPORTANT: set whatever timer is used to XOR mode in the .ioc file, output channel will always be CH1
 * For timer block diagram check RM0440 pg.1238
 */

#include "HallSensor.h"
#include "3PhPWM.h"

bool prev = 0;
uint32_t ICVal1, ICVal2, diff;
uint32_t sum = 0;
uint32_t cntarr[30] = {0};
int16_t phaseref;
int16_t filteredspd[1];
uint32_t speeed;
int cntptr = 0;
int elapsed = 0;
int halla, hallb, hallc, incnt, interruptflag;
double avgo, avgtot;
extern TIM_HandleTypeDef htim2, htim3;
extern tripwm tri;
extern float DC;
extern FMAC_HandleTypeDef hfmac;
extern FMAC_FilterConfigTypeDef sFmacConfig;
extern uint16_t outarraysize, inarraysize;
extern int16_t phase;
int outrdy = 0;

uint32_t movingavg(uint32_t *arr, uint32_t *sum, int ptr, int len, uint32_t nxtnum){
	*sum = *sum - arr[ptr] + nxtnum;
	arr[ptr] = nxtnum;
	return *sum/len;
}

HallSensors::HallSensors(TIM_HandleTypeDef *halltim, bool angle, long BASEFREQ, long PSC, GPIO_TypeDef* GPIOporthalla, uint32_t GPIOpinhalla, GPIO_TypeDef *GPIOporthallb, uint32_t GPIOpinhallb, GPIO_TypeDef *GPIOporthallc, uint32_t GPIOpinhallc ){ //CH1 is used for XOR functionality
	halltimn = halltim;
	HallAngle = angle;
	BASEFREQ_ = BASEFREQ;
	PSC_ = PSC + 1;
	HALLAPORT = GPIOporthalla;
	HALLBPORT = GPIOporthallb;
	HALLCPORT = GPIOporthallc;
	HALLAPIN = GPIOpinhalla;
	HALLBPIN = GPIOpinhallb;
	HALLCPIN = GPIOpinhallc;
	convfactor = (BASEFREQ_/(PSC_));
}


void HallSensors::init(){
	HAL_TIM_IC_Start_IT(halltimn, TIM_CHANNEL_1);
	halltimn->Instance->CCMR1 |= (0x04UL << 4U); //IC1F Debounce
	halltimn->Instance->CCER |= (0x05UL << 1U); //Set CH1 to detect both edges
	convfactor = 1000000/(convfactor);
}

void HallSensors::deinit(){
	HAL_TIM_IC_Stop_IT(halltimn, TIM_CHANNEL_1);
}

float HallSensors::RPMCalc(){ //eRPM not Mechanical RPM
	float RPS = 6/speed();
	RPM = 60*RPS;
	return RPM;
}

float HallSensors::speed(){
	uint32_t avgcnt = 0;
	for(int i = 0; i <  29; i++){
		avgcnt += cntarr[i];
	}
	avgtot = avgcnt;
	uint32_t avg = avgcnt/30;
	avgo = avg;
	float us = avg*convfactor;
	return us;//returns average hall sensor period in microseconds
}

uint32_t HallSensors::internalspd(){
	uint32_t avgcnt = 0;
	for(int i = 0; i <  30; i++){
		avgcnt += cntarr[i];
	}
	avgtot = avgcnt;
	uint32_t avg = avgcnt/30;
	speeds = avg;
	return speeds;
}

int HallSensors::Step(){//in main pass step into class
	int step = stepact;
	return step;
}

HallSensors HallSensor(&htim2, 1, 170*MM, 169, HALLAGPIOPORT, HALLAGPIOPIN, HALLBGPIOPORT, HALLBGPIOPIN, HALLCGPIOPORT, HALLCGPIOPIN);
HallSensors BEMF(&htim3, 1, 170*MM, 169, BEMFAGPIOPORT, BEMFAGPIOPIN, BEMFBGPIOPORT, BEMFBGPIOPIN, BEMFCGPIOPORT, BEMFCGPIOPIN);


void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim){
	if(htim == HallSensor.halltimn){
	if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1){
		if(HallSensor.stepact == stepdet(&HallSensor)){return;}
		ITM->PORT[2].u8 = 0xaa;
		elapsed = 0;
		if((prev == 0)){
			htim->Instance->CNT = 0;
			ICVal1 = 0;
			prev = 1;
		}
		else if((prev == 1)){
			ICVal2 = htim->Instance->CCR1;
			if(ICVal2 > ICVal1){
			diff = ICVal2 - ICVal1;
			sum += sum + diff - cntarr[cntptr];
			cntarr[cntptr] = diff;
			}
			else if(ICVal1 < ICVal2){
			diff = (0xffff - ICVal1) + ICVal2; //force overflow for final count
			sum += sum + diff - cntarr[cntptr];
			cntarr[cntptr] = diff;
			}
			if(cntptr < 29){
				cntptr++;
			}
			else{
				cntptr = 0;
			}
			prev = 0;
		}
		elapsed = 0;
	}
	elapsed = 0;
	HallSensor.internalspd();
	phase = phaseref;
	HallSensor.stepact = stepdet(&HallSensor);
//	tri.CommStep(stepdet(&HallSensor));
//	tri.CH1DC(40);
//	tri.CH2DC(40);
//	tri.CH3DC(40);
	ITM->PORT[2].u8 = 0xbb;
	}
	if(htim == BEMF.halltimn){
		if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1){
		if(BEMF.stepact == stepdet(&BEMF)){return;}
		BEMF.stepact = stepdet(&BEMF);
		tri.CommStep(stepdet(&BEMF));
		}
	}
}

int stepdet(HallSensors* HallSensor){
	int steptemp;

	if((HallSensor->HALLAPORT->IDR & HallSensor->HALLAPIN)!= 0x00U){halla = 0;}
	else{halla = 1;}
	if((HallSensor->HALLBPORT->IDR & HallSensor->HALLBPIN)!= 0x00U){hallb = 0;}
	else{hallb = 2;}
	if((HallSensor->HALLCPORT->IDR & HallSensor->HALLCPIN)!= 0x00U){hallc = 0;}
	else{hallc = 4;}

	switch(halla+hallb+hallc){
		case 1: //100 -> 0-60 deg
			steptemp = 1;
			phaseref = 32767;
			break;
		case 2: //010 ->120-180 deg
			steptemp = 3;
			phaseref = -10922;
			break;
		case 3: //110 -> 60-120 deg
			steptemp = 2;
			phaseref = -21844;
			break;
		case 4: //001 -> 180-240 deg
			steptemp = 5;
			phaseref = 10922;
			break;
		case 5: //101 -> 300-0 deg
			steptemp = 6;
			phaseref = 21844;
			break;
		case 6: //011 -> 120-180 deg
			steptemp = 4;
			phaseref = 0;
			break;
		default:
			steptemp = 0;
			break;
	}
	HallSensor->stepact = steptemp;
	return steptemp;
}

void HAL_FMAC_OutputDataReadyCallback(FMAC_HandleTypeDef *hfmac){
	outrdy++;
}

