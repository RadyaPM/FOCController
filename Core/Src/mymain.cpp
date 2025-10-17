/*
 * mymain.cpp
 *
 *  Created on: Jan 15, 2025
 *      Author: ASUS
 */
#include "main.h"
#include "mymain.h"
#include "3PhPWM.h"
#include "HallSensor.h"
#include "stm32g4xx_hal.h"
#include "stm32g431xx.h"
#include "math.h"
#include "PhaseClasses.h"
#include "StructUtils.h"
#include "arm_math.h" //video reference :https://www.youtube.com/watch?v=GH50tEgBpX8
#include "PID.h"
#include "ThirdHarmonicLUT.h"

extern tripwm tri;
extern int incnt, elapsed;
extern TIM_HandleTypeDef htim1, htim2;
extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc2, hdma_fmac_preload, hdma_fmac_write, hdma_fmac_read;
extern FMAC_HandleTypeDef hfmac;
extern DAC_HandleTypeDef hdac1;
extern HallSensors HallSensor, BEMF;
extern uint32_t diff;
extern int cntptr;
extern int16_t phaseref;

const int currsize = 7;

int swfreq = 0;
int spdloop;
uint16_t ADCRaw[5];
uint32_t rsttimer = 0;
uint16_t maxval = 795;
uint16_t VBAT[currsize], VBATMed;
extern float CA, CB, CC, CAavg, CBavg, CCavg, CCestim, IAlpha, IBeta, refanga, refangb, refangc;
extern void InsertionSort();
float DC = 0;

//TIM_HandleTypeDef htim1;
float sina, cosa, rad;
uint32_t tim2cnt, ind;
float Kp, Ki;
float rat;
double spd,tim,ang;
float lastang, qang, radang, sped;
uint16_t outarraysize = 1, inarraysize = 50;
int currfilt = 0, sect;
uint16_t increment;
int16_t phase, nxtphase, phasetmp;
bool sw = true;
bool Mode;

uint16_t curra[currsize],currb[currsize],currc[currsize],currvect[100];
uint16_t car, cbr, ccr, caf, cbf, ccf, CCR1, CCR2, CCR3;
uint32_t lasttime, prevph;
float CA = 0, CB = 0, CC = 0, VBATF = 0;
float CAavg, CBavg, CCavg, CNeut, CCestim,speed;
float IAlpha, IBeta, VAlpha, VBeta, Va, Vb, Vc, VA90, VB90, VC90, VBATRAW;
int currcnt = 0, filtcnt = 0;
float trgt = 0;
uint16_t OFFSET = 2026;
float ADCCONV = 2.79/4096;
int GAIN = 20;
float SRES = 0.005, DC1n, DC2n, DC3n;
double usspeed;
extern int interruptflag;
int stp;
float32_t Id, Iq, Vd, Vq;
int32_t resIq = 0, resId = 0;
int cyc = 0, step = 1, al = 6, currptr = 0, ssector = 0;
uint16_t DC1, DC2, DC3;
float eRPM;

extern FMAC_FilterConfigTypeDef sFmacConfig;
float anga = 0, angb = 0, angc = 0, rada, radb, radc;
float sinfa, cosfa, sinfb, cosfb, sinfc, cosfc;

float DInt, QInt, DErr, Qerr;

float THTR, THTF, mult = 0.5;

uint16_t counter = 1, counterx = 1;
float dcmod = 0;
int  SVA, SVB, SVC;

arm_pid_instance_f32 Idloop, Iqloop;

Vector3 abcCurrent;
Vector2 alphabetaCurrent;
Vector2 dqCurrent;
Vector2 dqVoltage;
Vector2 alphabetaVoltage;
Vector3 abcVoltage;

FloatMAF IDFilter;
FloatMAF IQFilter;
FloatMAF THT, Vbat;
FloatMAF Ia, Ib, Ic;

Motor BLDC;
Inverter MyInverter;

void CordicInit(){
	CORDIC->CSR &= 0x0U; //Clear CORDIC Register
	CORDIC->CSR |= (0x0UL << (0U)); //Set FUNC to COSINE MODE
	CORDIC->CSR |= (0x0FUL << (4U)); //Set Precision to 1 for fastest calculations
	CORDIC->CSR |= (0x0UL << (8U)); //Because SCALE is not applicable to SINE and COSINE set it to 0
	CORDIC->CSR |= (0x0UL << (19U)); //Receive only one result from CORDIC
	CORDIC->CSR |= (0x0UL << (20U)); //Set to 16-bit ARGs
	CORDIC->CSR |= (0x1UL << (21U)); //16-bit ARG size
	CORDIC->CSR |= (0x1UL << (22U)); // 16-bit return vals
}

void RunCordic(float theta, float *cos, float *sin){ //note theta is in radians
	volatile unsigned int cordicdata = 0x7fff0000; //set multiplier to 1
	int32_t thetacon = theta*10430; //CORDIC takes q1.15 notation 15 bit fractional value between -pi and pi
	//Qm.n value = ((OGVal)/(m))*2^n
	cordicdata += thetacon; //append angle value to complete ARG1 and ARG2
	CORDIC->WDATA = cordicdata; //data is sent to CORDIC for computation
	uint32_t cordout = CORDIC->RDATA;//data is read from RDATA register, in 16 bit mode RES1 is bits 0-15 and RES2 is bits 16-31
	int16_t cordsin = ((cordout) >> 16); //set bits 0-15 as zero and shift bits 16-31 Left until bits 16-31 are zeroed
	int16_t  cordcos = cordout&0xFFFF; //set bits 16-31 as zero and store as 16 bit int
	//OGVAL = (Qm.nval*m)/2^n
	*sin = (float)cordsin/32768.0f;
	*cos = (float)cordcos/32768.0f;
	//translate values back into floats
}


void swap(uint16_t* a, uint16_t* b){ //directly modify the value in the buffer by dereferencing and writing to the provided address to work around Cs 'pass by value' nature
	uint16_t temp;
	temp = *a; // think of * as 'value of an &(address)'
	*a = *b;   //by modifying the values this way we are directly changing the value of the data at the pointed adress
	*b = temp;
}

float ConvCurrent(float adcin, uint16_t offset, float adcconv, int ampgain, float shuntres){
	adcin = adcin - offset; //subtract adc value with the offset value
	adcin = adcin*adcconv; //convert it into actual differential voltage
	adcin = adcin / ampgain; //divide by amplifier gain to get the actual voltage drop across the resistor
	float amps = adcin/shuntres; //get the actual current in A
	amps = amps*1000; // [OPTIONAL] convert A to mA
	return amps;
}


void InsertionSort(uint16_t Curru[], int n){
	for(int i = 1; i < n; ++i){
		uint16_t key = Curru[i];
		int j = i - 1;

		while(j >= 0 && Curru[j] > key){
			Curru[j + 1] = Curru[j]; //<-- Curru[j] is usually key
			j = j - 1;
		}
		Curru[j + 1] = key;
	}
}


int mymain(){
	Idloop.Kp = 0.0000002;
	Idloop.Ki = 0.0000000005;
	Idloop.Kd = 0;
	Iqloop.Kp = 0.0000125;
	Iqloop.Ki = 0.000000002;
	Iqloop.Kd = 0;
	arm_pid_init_f32(&Idloop, 1);
	arm_pid_init_f32(&Iqloop, 1);
	MAFinit(&IQFilter);
	MAFinit(&IDFilter);
	MAFinit(&Ia);
	MAFinit(&Ib);
	MAFinit(&Ic);
	MAFinit(&THT);
	MAFinit(&Vbat);
	InverterInit(&MyInverter, &tri);
	CordicInit();
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);
	//HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
	//HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
	//HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
	//HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 100);
	//DAC1->DHR12R1 = 1000;
	DC = 0;
	sw = false;
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
	MyInverter.InverterSwitches->CH1DC(DC);
	MyInverter.InverterSwitches->CH2DC(DC);
	MyInverter.InverterSwitches->CH3DC(DC);
//	MotorInit(&BLDC, &HallSensor);
	if((stepdet(&HallSensor) == 7) || (stepdet(&HallSensor)) == 0)
	{
		Mode = 0;
		int OLSteps = 6;
		MotorInit(&BLDC, &BEMF);
		BLDC.MotorHall->deinit();
			if(OLSteps > 1)
			{
			MyInverter.InverterSwitches->CommStep(OLSteps);
			OLSteps -= 1;
			}
			else if(OLSteps == 1)
			{
			MyInverter.InverterSwitches->CommStep(OLSteps);
			OLSteps = 6;
			}
			HAL_Delay(1);
			//MyInverter.InverterSwitches->ActivateAll();
			HAL_ADC_Start_DMA(&hadc1, (uint32_t *)ADCRaw, 5);
	}
	else
	{
		Mode = 1;
		MotorInit(&BLDC, &HallSensor);
		MyInverter.InverterSwitches->CommStep(stepdet(BLDC.MotorHall));
		MyInverter.InverterSwitches->CH1DC(DC);
		MyInverter.InverterSwitches->CH2DC(DC);
		MyInverter.InverterSwitches->CH3DC(DC);
		MyInverter.InverterSwitches->ActivateAll();
		MyInverter.InverterSwitches->DeadtimeConfig(80);
		HAL_ADC_Start_DMA(&hadc1, (uint32_t *)ADCRaw, 5);
		HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_4);
		//HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1);
		MyInverter.InverterSwitches->htimxn->Instance->DIER |= (0x01UL << 4U);
	}

	while(1){
//		switch (al){
//		case 1:
//			MyInverter.InverterSwitches->AAlign();
//			HAL_Delay(50);
//			stepdet(&HallSensor);
//			break;
//		case 2:
//			MyInverter.InverterSwitches->ABAlign();
//			HAL_Delay(50);
//			stepdet(&HallSensor);
//			break;
//		case 3:
//			MyInverter.InverterSwitches->BAlign();
//			HAL_Delay(50);
//			stepdet(&HallSensor);
//			break;
//		case 4:
//			MyInverter.InverterSwitches->BCAlign();
//			HAL_Delay(50);
//			stepdet(&HallSensor);
//			break;
//		case 5:
//			MyInverter.InverterSwitches->CAlign();
//			HAL_Delay(50);
//			stepdet(&HallSensor);
//			break;
//		case 6:
//			MyInverter.InverterSwitches->ACAlign();
//			HAL_Delay(50);
//			stepdet(&HallSensor);
//			break;
//
//		}
//				MyInverter.InverterSwitches->CH1DC(DC);
//				MyInverter.InverterSwitches->CH2DC(DC);
//				MyInverter.InverterSwitches->CH3DC(DC);
//				qang = mapDC(HallSensor.stepact, 1, 6, 0, 300);
//				HAL_Delay(1000);
	}
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc){
	if(hadc == &hadc1){
	ITM->PORT[1].u8 = 0xaa;
	car = ADCRaw[0];
	cbr = ADCRaw[1];
	ccr = ADCRaw[2];
	if((currcnt < (currsize - 1))){
		curra[currcnt] = ADCRaw[0];
		currb[currcnt] = ADCRaw[1];
		currc[currcnt] = ADCRaw[2];
		VBAT[currcnt] = ADCRaw[3];
		currcnt++;
		//return;
		}
	else if((currcnt == (currsize - 1))){
		curra[currcnt] = ADCRaw[0];
		currb[currcnt] = ADCRaw[1];
		currc[currcnt] = ADCRaw[2];
		VBAT[currcnt] = ADCRaw[3];
		currcnt = 0;
	}
	InsertionSort(curra, currsize);
	InsertionSort(currb, currsize);
	InsertionSort(currc, currsize);
	InsertionSort(VBAT, currsize);
	caf = (curra[2] + curra[3] + curra[4])/3;
	cbf = (currb[2] + currb[3] + currb[4])/3;
	ccf = (currc[2] + currc[3] + currc[4])/3;
	VBATMed = (VBAT[2] + VBAT[3] + VBAT[4])/3;
//	caf = curra[3];
//	cbf = currb[3];
//	ccf = currc[3];
	abcCurrent.a = ConvCurrent(caf, OFFSET, ADCCONV, GAIN, SRES);
	abcCurrent.b = ConvCurrent(cbf, OFFSET, ADCCONV, GAIN, SRES);
	abcCurrent.c = ConvCurrent(ccf, OFFSET, ADCCONV, GAIN, SRES);
	VBATRAW = ((float)VBATMed)*ADCCONV*21;
	VBATRAW = 1.01*VBATRAW;
	VBATF = FilterComp(VBATRAW, &Vbat);
	THTR = mapDC(ADCRaw[4], 600, 4095, 0, 8000);
	THTR = -1 * THTR;
	THTF = FilterComp(THTR, &THT);
	if(THTF < 300){
		THTR = 0;
		THTR = -1 * THTF;
	}
	//trgt = THTF;
	ITM->PORT[1].u8 = 0xbb;
	}
}

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim){
	if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4){
		swfreq++;
		rsttimer++;
		ITM->PORT[0].u8 = 0xaa;
		tim2cnt = TIM2->CNT;
		elapsed += 1;
		//stepdet(BLDC.MotorHall);
		speed = tim2cnt*(BLDC.MotorHall->convfactor);
		sped = BLDC.MotorHall->speed();
		//float rat = (50*elapsed)/(sped);
		stp = (50*elapsed)/(sped)*(65536/6);
		phasetmp = phaseref - stp;
		phase = phasetmp;
		//DOORS STUCK
		if(phase < (phaseref - 10922)){phase = phaseref;}
		if((phaseref == -21844) && (phase > 0)){phase = phaseref;}
		if(elapsed > 40000){phase = phaseref;}

		if(rsttimer > 1200000){ //reset state variables after 5 minutes
			arm_pid_init_f32(&Idloop, 1);
			arm_pid_f32(&Iqloop, 1);
			rsttimer = 0;
		}
//		counter = ((50*elapsed)/(sped)) * SECTLEN;
//		if(counter > SECTLEN){counter = SECTLEN;}
//		switch(BLDC.MotorHall->stepact){
//			case 1: //100
//				//DC1 = Falling[counter];
//				DC1 = THILUT[FALLINGStart + counter];
//				//DC2 = ZeroPT2[counter];
//				DC2 = THILUT[ZERO2Start + counter];
//				//DC3 = Hump1[counter];
//				DC3 = THILUT[HUMP1Start + counter];
//				break;
//			case 2: //110
//				//DC1 = Hump2[counter];
//				DC1 = THILUT[HUMP2Start + counter];
//				//DC2 = ZeroPT1[counter];
//				DC2 = THILUT[ZERO1Start + counter];
//				//DC3 = Rising[counter];
//				DC3 = THILUT[RISINGStart + counter];
//				break;
//			case 3: //010
//				//DC1 = Hump1[counter];
//				DC1 = THILUT[HUMP1Start + counter];
//				//DC2 = Falling[counter];
//				DC2 = THILUT[FALLINGStart + counter];
//				//DC3 = ZeroPT2[counter];
//				DC3 = THILUT[ZERO2Start + counter];
//				break;
//			case 4: //011
//				//DC1 = Rising[counter];
//				DC1 = THILUT[RISINGStart + counter];
//				//DC2 = Hump2[counter];
//				DC2 = THILUT[HUMP2Start + counter];
//				//DC3 = ZeroPT1[counter];
//				DC3 = THILUT[ZERO1Start + counter];
//				break;
//			case 5: //001
//				//DC1 = ZeroPT2[counter];
//				DC1 = THILUT[ZERO2Start + counter];
//				//DC2 = Hump1[counter];
//				DC2 = THILUT[HUMP1Start + counter];
//				//DC3 = Falling[counter];
//				DC3 = THILUT[FALLINGStart + counter];
//				break;
//			case 6: //101
//				//DC1 = ZeroPT1[counter];
//				DC1 = THILUT[ZERO1Start + counter];
//				//DC2 = Rising[counter];
//				DC2 = THILUT[RISINGStart + counter];
//				//DC3 = Hump2[counter];
//				DC3 = THILUT[HUMP2Start + counter];
//				break;
//		}
//		DC1n = (DC1 * LUTNorm);
//		DC2n = (DC2 * LUTNorm);
//		DC3n = (DC3 * LUTNorm);

		//nxtphase = phaseref - 10924;
//		if((phaseref - phase) < 0){
//			phase = phaseref;
//		}
//		if(elapsed > 1000){
//			phase = phaseref;
//		}
//		phase = phaseref;
		qang = mapDC(phase, -32767, 32767, 0, 360);
		//qang += 90;
		radang = qang*(M_PI/180);
		RunCordic(radang, &cosa, &sina);
//		//constrain(radang, 0, 2*M_PI);
		alphabetaCurrent = ClarkeTransform(abcCurrent);
		dqCurrent = ParkTransform(alphabetaCurrent, sina, cosa);
		dqCurrent.a = FilterComp(dqCurrent.a, &IDFilter);
		dqCurrent.b = FilterComp(dqCurrent.b, &IQFilter);
		//dqCurrent.b = dqCurrent.b * -1;

		dqVoltage.b = arm_pid_f32(&Iqloop, trgt - dqCurrent.b);
		dqVoltage.a = arm_pid_f32(&Idloop, 0 - dqCurrent.a);

		if(dqVoltage.a > 1){dqVoltage.a = 1;}
		if(dqVoltage.a < -1){dqVoltage.a = -1;}

		if(dqVoltage.b > 1){dqVoltage.b = 1;}
		if(dqVoltage.b < -1){dqVoltage.b = -1;}

		alphabetaVoltage = InversePark(dqVoltage, sina, cosa);

		SVPWM(alphabetaVoltage.a, alphabetaVoltage.b, 0.86, 4249, &SVA, &SVB, &SVC, &sect);
		//mapinttofloat(SVA, 0, 4249, minto, maxto)

		//dcmod = arm_pid_f32(&Idloop, trgt - dqCurrent.a);

		if(dcmod > 1){dcmod = 1;}
		else if(dcmod < 0){dcmod = 0;}

		//dcmod = PID((dqCurrent.a * 0.001), dcmod, (trgt * 0.001), Dkpd, Dkid, 0, &DInt, &DErr, 0, 1);

		if(sw == true){
		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
		MyInverter.InverterSwitches->CommStep(BLDC.MotorHall->stepact);
		MyInverter.InverterSwitches->CH1DC(DC);
		MyInverter.InverterSwitches->CH2DC(DC);
		MyInverter.InverterSwitches->CH3DC(DC);
		}
		else{
		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
//		MyInverter.InverterSwitches->CH1DC(DC1n * DC * 1);
// 		MyInverter.InverterSwitches->CH2DC(DC2n * DC * 1);
//		MyInverter.InverterSwitches->CH3DC(DC3n * DC * 1);
		MyInverter.InverterSwitches->htimxn->Instance->CCR1 = SVA;
		MyInverter.InverterSwitches->htimxn->Instance->CCR2 = SVB;
		MyInverter.InverterSwitches->htimxn->Instance->CCR3 = SVC;
		MyInverter.InverterSwitches->ActivateAll();
		}
		CCR1 = TIM1->CCR1;
		CCR2 = TIM1->CCR2;
		CCR3 = TIM1->CCR3;

		ITM->PORT[0].u8 = 0xbb;
	}
}

void SensorlessCommutate(Inverter* InverterStruct)
{

}


