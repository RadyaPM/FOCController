/*
 * 3PhPWM.h
 *
 *  Created on: Dec 28, 2024
 *      Author: ASUS
 */

#ifndef INC_3PHPWM_H_
#define INC_3PHPWM_H_

#include "stm32g431xx.h" //Choose your specific board
#include "stm32g4xx_hal.h" //Choose the board family's Hardware Abstraction Layer (HAL)

#define MM 1000000 //Macros for easier frequency definition ex. 100MHz is 100*M
#define k 1000
#define PWM_CA 2
#define PWM_3 1
#define PWM_6 0

//For detailed register-level implementation of Timers check RM0440 if using stm32g4xx family
class tripwm{
public:
	tripwm(TIM_HandleTypeDef *htimx, long BASEFREQ, long TRGTFREQ, uint16_t PSC, int mode);//BASEFREQ is the APBx Clock Frequency connected to your timer peripheral
	void init(); //ARR value is (1/TRGTFREQ)/(1/BASEFREQ)
	void shutdown();
	void CH1DC(float DC); //DC has to be a float between 0-100
	void CH2DC(float DC); //DC has to be a float between 0-100
	void CH3DC(float DC); //DC has to be a float between 0-100
	void CommStep(uint8_t step);//step through a six step commutation table
	void ActivateAll();//diagnostic tool
	void DeadtimeConfig(uint8_t dtc); //Configure Deadtime, value is from 0-255 refer to rm0440 pg.1223 DTR2Register
	uint16_t internalOnTime();//tbd
	TIM_HandleTypeDef *htimxn;//Timer Handler defined in HAL
	void AAlign();
	void ABAlign();
	void BAlign();
	void BCAlign();
	void CAlign();
	void ACAlign();

private:
	long _BASEFREQ;//APBx Frequency
	long _TRGTFREQ;//PWM Target Frequency
	uint16_t _PSC;//Timer Prescaler
	uint16_t _ARR;//Auto Reload Register Value
	uint16_t _DC1, _DC2, _DC3;// Duty Cycle (Actual)
	uint8_t _step;// Commutation Step
	int pwmmode; //PWM Mode
	void AHBL();
	void AHCL();
	void BHCL();
	void BHAL();
	void CHAL();
	void CHBL();
};

uint16_t mapDC(float var, float min_from, float max_from, uint16_t min_to, uint16_t max_to);

#endif /* INC_3PHPWM_H_ */
