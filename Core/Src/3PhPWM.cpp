/*
 * 3PhPWM.cpp
 *
 *  Created on: Dec 28, 2024
 *      Author: ASUS
 */

#include "3PhPWM.h"
extern TIM_HandleTypeDef htim1;

float refanga, refangb, refangc;
extern uint16_t ZeroPT1[32], ZeroPT2[32], Hump1[32], Hump2[32], Rising[32], Falling[32];

tripwm::tripwm(TIM_HandleTypeDef *htimx, long BASEFREQ, long TRGTFREQ, uint16_t PSC, int mode){ //Class Constructor passes input variables to the private variables
	htimxn = htimx;
	_BASEFREQ = BASEFREQ;
	_TRGTFREQ = TRGTFREQ;
	_PSC = PSC+1;
	pwmmode = mode;
}

void tripwm::init(){ //Calculates the proper ARR Value and initializes Output Compare Peripherals
	//PWM Frwquency = BASEFREQ/(1+PSC)*(1+ARR)
	//BASEFREQ/PWMFreq = (1+PSC)*(1+ARR)
	//(1+ARR) = BASEFREQ/(PWMFreq*(1+PSC))
	_BASEFREQ = (_BASEFREQ/_PSC);
	_ARR = (((_BASEFREQ))/((_TRGTFREQ)*(_PSC))) - 1;
	//htimxn->Instance->DIER |= (0x01UL << 4U); //Enable CH4 Output Compare Interrupt
	if((pwmmode == PWM_3) || (pwmmode == PWM_6)){
		htimxn->Instance->ARR = _ARR;
		htimxn->Instance->CR1 &= ~(0x00UL << 8U); //tDTS is 170MHz
		htimxn->Instance->CR1 &= ~(0x03UL << 5U);
		htimxn->Instance->CR1 |= TIM_CR1_CEN;
		htimxn->Instance->BDTR |= (TIM_BDTR_OSSR|TIM_BDTR_OSSI); //Enables Off state output
		htimxn->Instance->BDTR |= TIM_BDTR_MOE;
	}
	else if(pwmmode == PWM_CA){
		_ARR = _ARR/2;
		htimxn->Instance->ARR = _ARR;
		htimxn->Instance->CR1 &= ~(0x00UL << 8U);
		htimxn->Instance->CR1 |= (0x03UL << 5U);
		htimxn->Instance->CR1 |= TIM_CR1_CEN;
		htimxn->Instance->BDTR |= (TIM_BDTR_OSSR|TIM_BDTR_OSSI); //Enables Off state output
		htimxn->Instance->BDTR |= TIM_BDTR_MOE;
	}
	htimxn->Instance->CCMR1 |= (0x01UL << 3U);
	htimxn->Instance->CCMR1 |= (0x01UL << 11U);
	htimxn->Instance->CCMR2 |= (0x01UL << 3U);
	htimxn->Instance->CCR1 = 0;
	htimxn->Instance->CCR2 = 0;
	htimxn->Instance->CCR3 = 0;
	htimxn->Instance->CCR4 = _ARR;
}

void tripwm::CH1DC(float DC){ //Sets Duty Cycle
	uint16_t tempDC;
	tempDC = mapDC(DC, 0, 100, 0, _ARR);
	if((pwmmode == PWM_3) || (pwmmode == PWM_6)){
	htimxn->Instance->CCR1 = tempDC;
	}
	else if(pwmmode == PWM_CA){
		htimxn->Instance->CCR1 = _ARR - tempDC;
	}
	_DC1 = tempDC;
}

void tripwm::CH2DC(float DC){
	uint16_t tempDC;
	tempDC = mapDC(DC, 0, 100, 0, _ARR);
	if((pwmmode == PWM_3) || (pwmmode == PWM_6)){
	htimxn->Instance->CCR2 = tempDC;
	}
	else if(pwmmode == PWM_CA){
		htimxn->Instance->CCR2 = _ARR - tempDC;
	}
	_DC2 = tempDC;
}

void tripwm::CH3DC(float DC){
	uint16_t tempDC;
	tempDC = mapDC(DC, 0, 100, 0, _ARR);
	if((pwmmode == PWM_3) || (pwmmode == PWM_6)){
	htimxn->Instance->CCR3 = tempDC;
	}
	else if(pwmmode == PWM_CA){
		htimxn->Instance->CCR3 = _ARR - tempDC;
	}
	_DC3 = tempDC;
}

void tripwm::CommStep(uint8_t step){
	_step = step;
	switch(step){
		case 1: //100
			if((pwmmode == PWM_3) || (pwmmode == PWM_6) || (pwmmode == PWM_CA)){ //AZ, B-, C+
				//BHCL();
				CHBL();
			}
			break;
		case 2: //110
			if((pwmmode == PWM_3) || (pwmmode == PWM_6) || (pwmmode == PWM_CA)){//A+, B-, CZ
				//BHAL();
				AHBL();
				refangc = 0;
			}
			break;
		case 3: //010
			if((pwmmode == PWM_3) || (pwmmode == PWM_6) || (pwmmode == PWM_CA)){//A+, BZ, C-
				//CHAL();
				AHCL();

			}
			break;
		case 4: //011
			if((pwmmode == PWM_3) || (pwmmode == PWM_6) || (pwmmode == PWM_CA)){//AZ, B+, C-
				//CHBL();
				BHCL();


			}
			break;
		case 5: //001
			if((pwmmode == PWM_3) || (pwmmode == PWM_6) || (pwmmode == PWM_CA)){//A-, B+, CZ
				//AHBL();
				BHAL();

				//BHCL();
			}
			break;
		case 6: //101
			if((pwmmode == PWM_3) || (pwmmode == PWM_6) || (pwmmode == PWM_CA)){//A-, BZ, C+
				//AHCL();
				CHAL();
				//BHAL();
				refangb = 0;
			}
			break;
		default:
			shutdown();
			break;
	}
}

void tripwm::DeadtimeConfig(uint8_t dtc){ //TDts = 5.9 ns
	htimxn->Instance->BDTR |= (dtc << 0UL);

}

void tripwm::ActivateAll(){
	htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR1 |= (0x07UL << 4U);
	htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
	htimxn->Instance->CCMR1 |= (0x07UL << 12U);
	htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR2 |= (0x07UL << 4U);
	htimxn->Instance->CCER |= ((TIM_CCER_CC1E)|(TIM_CCER_CC1NE)|(TIM_CCER_CC2E)|(TIM_CCER_CC2NE)|(TIM_CCER_CC3E)|(TIM_CCER_CC3NE));
	htimxn->Instance->CCER &= ~((TIM_CCER_CC1P)|(TIM_CCER_CC1NP)|(TIM_CCER_CC2P)|(TIM_CCER_CC2NP)|(TIM_CCER_CC3P)|(TIM_CCER_CC3NP));
}

void tripwm::shutdown(){
	htimxn->Instance->CCER &= ~((TIM_CCER_CC1E)|(TIM_CCER_CC1NE)|(TIM_CCER_CC2E)|(TIM_CCER_CC2NE)|(TIM_CCER_CC3E)|(TIM_CCER_CC3NE));
	htimxn->Instance->CCER |= ((TIM_CCER_CC1P)|(TIM_CCER_CC2P)|(TIM_CCER_CC3P));
}

void tripwm::AHBL(){
	if(pwmmode == PWM_3){
		//A->PWM
		//Switch A to PWM Mode 1
		htimxn->Instance->CCMR1 &= ~(0x07UL << (4U));
		htimxn->Instance->CCMR1 |= (0x06UL << (4U));
		//Set Polarity of PWMs
		htimxn->Instance->CCER |= (0x05UL << (0U));
		htimxn->Instance->CCER &= ~(0x0AUL << (0U));
		//BH -> LOW || BL -> HIGH
		htimxn->Instance->CCMR1 &= ~(0x07UL << (12U));
		htimxn->Instance->CCMR1 |= (0x05UL << (12U));
		htimxn->Instance->CCER |= (0x0FUL << (4U));
		//CH -> LOW || CL -> LOW
		htimxn->Instance->CCMR2 &= ~(0x07UL << (4U));
		htimxn->Instance->CCMR2 |= (0x05UL << (4U));
		htimxn->Instance->CCER |= (0x07UL << (8U));
		htimxn->Instance->CCER &= ~(0x08UL << (8U));
	}
	else if(pwmmode == PWM_6){
		//A->PWM with polarity A
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x06UL << 4U);
		htimxn->Instance->CCER |= (0x05UL << 0U);
		htimxn->Instance->CCER &= ~(0x0AUL << 0U);
		//B->PWM Low Side Synced with High Side A PWM
		//refer to pg. 1210 of rm0440, polarity is NOT complementary when primary output is disabled
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x06UL << 12U);
		htimxn->Instance->CCER &= ~(0x0FUL << 4U);
		htimxn->Instance->CCER |= (0x0FUL << 4U);//Only Complementary Output is enabled
		//C OFF
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x05UL << 4U); //Force Active
		htimxn->Instance->CCER |= (0x07UL << 8U);
		htimxn->Instance->CCER &= ~(0x08UL << 8U); //Complementary polarity is reversed so that it stays low with bottom Signal

	}
	else if(pwmmode == PWM_CA){
		//A->PWM with polarity A (MODE2)
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x07UL << 4U);
		htimxn->Instance->CCER |= (0x05UL << 0U);
		htimxn->Instance->CCER &= ~(0x0AUL << 0U);
		//B->PWM Low Side Synced with HS PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x07UL << 12U);
		htimxn->Instance->CCER &= ~(0x0FUL << 4U);
		htimxn->Instance->CCER |= (0x04UL << 4U);
		//C OFF
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x05UL << 4U);
		htimxn->Instance->CCER |= (0x07UL << 8U);
		htimxn->Instance->CCER &= ~(0x08UL << 8U);
	}
}

void tripwm::AHCL(){
	if(pwmmode == PWM_3){
		//A->PWM
		//Switch A to PWM Mode 1
		htimxn->Instance->CCMR1 &= ~(0x07UL << (4U));
		htimxn->Instance->CCMR1 |= (0x06UL << (4U));
		//Set Polarity
		htimxn->Instance->CCER |= (0x05UL << (0U));
		htimxn->Instance->CCER &= ~(0x0AUL << (0U));
		//BH -> LOW || BL -> LOW
		htimxn->Instance->CCMR1 &= ~(0x07UL << (12U));
		htimxn->Instance->CCMR1 |= (0x05UL << (12U));
		htimxn->Instance->CCER |= (0x07UL << (4U));
		htimxn->Instance->CCER &= ~(0x08UL << (4U));
		//CH -> LOW || CL -> HIGH
		htimxn->Instance->CCMR2 &= ~(0x07UL << (4U));
		htimxn->Instance->CCMR2 |= (0x05UL << (4U));
		htimxn->Instance->CCER |= (0x0FUL << (8U));
	}
	else if(pwmmode == PWM_6){
		//A->PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x06UL << 4U);
		htimxn->Instance->CCER |= (0x05UL << 0U);
		htimxn->Instance->CCER &= ~(0x0AUL << 0U);
		//B OFF
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x05UL << 12U);
		htimxn->Instance->CCER |= (0x07UL << 4U);
		htimxn->Instance->CCER &= ~(0x08UL << 4U);
		//C->Low Side PWM Synced with High Side A PWM
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x06UL << 4U);
		htimxn->Instance->CCER &= ~(0x0FUL << 8U);
		htimxn->Instance->CCER |= (0x0FUL << 8U);
	}
	else if (pwmmode == PWM_CA) {
		//A->PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x07UL << 4U);
		htimxn->Instance->CCER |= (0x05UL << 0U);
		htimxn->Instance->CCER &= ~(0x0AUL << 0U);
		//B->OFF
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x05UL << 12U);
		htimxn->Instance->CCER |= (0x07UL << 4U);
		htimxn->Instance->CCER &= ~(0x08UL << 4U);
		//C->Synced w/ HS
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x07UL << 4U);
		htimxn->Instance->CCER &= ~(0x0FUL << 8U);
		htimxn->Instance->CCER |= (0x04UL << 8U);
	}
}

void tripwm::BHCL(){
	if(pwmmode == PWM_3){
		//AH -> LOW || AL -> LOW
		htimxn->Instance->CCMR1 &= ~(0x07UL << (4U));
		htimxn->Instance->CCMR1 |= (0x05UL << (4U));
		htimxn->Instance->CCER |= (0x07UL << (0U));
		htimxn->Instance->CCER &= ~(0x08UL << (0U));
		//B->PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << (12U));
		htimxn->Instance->CCMR1 |= (0x06UL << (12U));
		//Set Polarity
		htimxn->Instance->CCER |= (0x05UL << (4U));
		htimxn->Instance->CCER &= ~(0x0AUL << (4U));
		//CH -> LOW || CL -> HIGH
		htimxn->Instance->CCMR2 &= ~(0x07UL << (4U));
		htimxn->Instance->CCMR2 |= (0x05UL << (4U));
		htimxn->Instance->CCER |= (0x0FUL << (8U));
	}
	else if(pwmmode == PWM_6){
		//A->OFF
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x05UL << 4U);
		htimxn->Instance->CCER |= (0x07UL << 0U);
		htimxn->Instance->CCER &= ~(0x08UL << 0U);
		//B->PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x06UL << 12U);
		htimxn->Instance->CCER |= (0x05UL << 4U);
		htimxn->Instance->CCER &= ~(0x0AUL << 4U);
		//C->Low Side PWM Synced with High Side B PWM
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x06UL << 4U);
		htimxn->Instance->CCER &= ~(0x0FUL << 8U);
		htimxn->Instance->CCER |= (0x0FUL << 8U);

	}
	else if (pwmmode == PWM_CA) {
		//A->OFF
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x05UL << 4U);
		htimxn->Instance->CCER |= (0x07UL << 0U);
		htimxn->Instance->CCER &= ~(0x08UL << 0U);
		//B->PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x07UL << 12U);
		htimxn->Instance->CCER &= ~(0x0AUL << 4U);
		htimxn->Instance->CCER |= (0x05UL << 4U);
		//C->Synced w/ HS
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x07UL << 4U);
		htimxn->Instance->CCER &= ~(0x0FUL << 8U);
		htimxn->Instance->CCER |= (0x04UL << 8U);
	}
}

void tripwm::BHAL(){
	if(pwmmode == PWM_3){
		//AH -> LOW || AL -> HIGH
		htimxn->Instance->CCMR1 &= ~(0x07UL << (4U));
		htimxn->Instance->CCMR1 |= (0x05UL << (4U));
		htimxn->Instance->CCER |= (0x0FUL << (0U));
		//B -> PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << (12U));
		htimxn->Instance->CCMR1 |= (0x06UL << (12U));
		//Set Polarity
		htimxn->Instance->CCER |= (0x05UL << (4U));
		htimxn->Instance->CCER &= ~(0x0AUL << (4U));
		//CH -> LOW || CL -> LOW
		htimxn->Instance->CCMR2 &= ~(0x07UL << (4U));
		htimxn->Instance->CCMR2 |= (0x05UL << (4U));
		htimxn->Instance->CCER |= (0x07UL << (8U));
		htimxn->Instance->CCER &= ~(0x08UL << (8U));
	}
	else if(pwmmode == PWM_6){
		//A->Low Side PWM Synced with High Side B PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x06UL << 4U);
		htimxn->Instance->CCER &= ~(0x0FUL << 0U);
		htimxn->Instance->CCER |= (0x0FUL << 0U);
		//B->PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x06UL << 12U);
		htimxn->Instance->CCER |= (0x05UL << 4U);
		htimxn->Instance->CCER &= ~(0x0AUL << 4U);
		//C->OFF
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x05UL << 4U);
		htimxn->Instance->CCER |= (0x07UL << 8U);
		htimxn->Instance->CCER &= ~(0x08UL << 8U);
	}
	else if(pwmmode == PWM_CA){
		//A->Synced w/ HS
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x07UL << 4U);
		htimxn->Instance->CCER &= ~(0x0FUL << 0U);
		htimxn->Instance->CCER |= (0x04UL << 0U);
		//B->PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x07UL << 12U);
		htimxn->Instance->CCER |= (0x05UL << 4U);
		htimxn->Instance->CCER &= ~(0x0A << 4U);
		//C->OFF
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x05UL << 4U);
		htimxn->Instance->CCER &= ~(0x08UL << 8U);
		htimxn->Instance->CCER |= (0x07UL << 8U);
	}
}

void tripwm::CHAL(){
	if(pwmmode == PWM_3){
		//AH -> LOW || AL -> HIGH
		htimxn->Instance->CCMR1 &= ~(0x07UL << (4U));
		htimxn->Instance->CCMR1 |= (0x05UL << (4U));
		htimxn->Instance->CCER |= (0x0FUL << (0U));
		//BH -> LOW || BL -> LOW
		htimxn->Instance->CCMR1 &= ~(0x07UL << (12U));
		htimxn->Instance->CCMR1 |= (0x05UL << (12U));
		htimxn->Instance->CCER |= (0x07UL << (4U));
		htimxn->Instance->CCER &= ~(0x08UL << (4U));
		//C -> PWM
		htimxn->Instance->CCMR2 &= ~(0x07UL << (4U));
		htimxn->Instance->CCMR2 |= (0x06UL << (4U));
		//Set Polarity
		htimxn->Instance->CCER |= (0x05UL << (8U));
		htimxn->Instance->CCER &= ~(0x0AUL << (8U));
	}
	else if(pwmmode == PWM_6){
		//A->Low Side PWM is Synced with High Side C PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x06UL << 4U);
		htimxn->Instance->CCER &= ~(0x0FUL << 0U);
		htimxn->Instance->CCER |= (0x0FUL << 0U);
		//B->OFF
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x05UL << 12U);
		htimxn->Instance->CCER |= (0x07UL << 4U);
		htimxn->Instance->CCER &= ~(0x08UL << 4U);
		//C->PWM
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x06UL << 4U);
		htimxn->Instance->CCER |= (0x05UL << 8U);
		htimxn->Instance->CCER &= ~(0x0AUL << 8U);
	}
	else if(pwmmode == PWM_CA){
		//A->Synced with HS
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x07UL << 4U);
		htimxn->Instance->CCER &= ~(0x0FUL << 0U);
		htimxn->Instance->CCER |= (0x04UL << 0U);
		//B->OFF
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x05UL << 12U);
		htimxn->Instance->CCER |= (0x07UL << 4U);
		htimxn->Instance->CCER &= ~(0x08UL << 4U);
		//C->PWM
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x07UL << 4U);
		htimxn->Instance->CCER &= ~(0x0AUL << 8U);
		htimxn->Instance->CCER |= (0x05UL << 8U);
	}
}

void tripwm::CHBL(){
	if(pwmmode == PWM_3){
		//AH -> LOW || AL -> LOW
		htimxn->Instance->CCMR1 &= ~(0x0FUL << (4U));
		htimxn->Instance->CCMR1 |= (0x05UL << (4U));
		htimxn->Instance->CCER |= (0x07UL << (0U));
		htimxn->Instance->CCER &= ~(0x08UL << (0U));
		//BH -> LOW || BL -> HIGH
		htimxn->Instance->CCMR1 &= ~(0x0FUL << (12U));
		htimxn->Instance->CCMR1 |= (0x05UL << (12U));
		htimxn->Instance->CCER |= (0x0FUL << (4U));
		//C -> PWM
		htimxn->Instance->CCMR2 &= ~(0x0FUL << (4U));
		htimxn->Instance->CCMR2 |= (0x06UL << (4U));
		//Set Polarity
		htimxn->Instance->CCER |= (0x05UL << (8U));
		htimxn->Instance->CCER &= ~(0x0AUL << (8U));
	}
	else if(pwmmode == PWM_6){
		//A -> OFF
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x05UL << 4U);
		htimxn->Instance->CCER |= (0x07UL << 0U);
		htimxn->Instance->CCER &= ~(0x08UL << 0U);
		//B->Low Side PWM is Synced with High Side C PWM
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x06UL << 12U);
		htimxn->Instance->CCER &= ~(0x0FUL << 4U);
		htimxn->Instance->CCER |= (0x0FUL << 4U);
		//C-> PWM
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x06UL << 4U);
		htimxn->Instance->CCER |= (0x05UL << 8U);
		htimxn->Instance->CCER &= ~(0x0AUL << 8U);
	}
	else if(pwmmode == PWM_CA){
		//A -> OFF
		htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR1 |= (0x05UL << 4U);
		htimxn->Instance->CCER &= ~(0x08UL << 0U);
		htimxn->Instance->CCER |= (0x07UL << 0U);
		//B -> Synced w/ HS
		htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
		htimxn->Instance->CCMR1 |= (0x07UL << 12U);
		htimxn->Instance->CCER &= ~(0x0FUL << 4U);
		htimxn->Instance->CCER |= (0x04UL << 4U);
		//C -> PWM
		htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
		htimxn->Instance->CCMR2 |= (0x07UL << 4U);
		htimxn->Instance->CCER &= ~(0x0FUL << 8U);
		htimxn->Instance->CCER |= (0x05UL << 8U);
	}
}

void tripwm::AAlign(){
	//A->PWM with polarity A
	htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR1 |= (0x06UL << 4U);
	htimxn->Instance->CCER |= (0x05UL << 0U);
	htimxn->Instance->CCER &= ~(0x0AUL << 0U);
	//B->PWM Low Side Synced with High Side A PWM
	//refer to pg. 1210 of rm0440, polarity is NOT complementary when primary output is disabled
	htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
	htimxn->Instance->CCMR1 |= (0x06UL << 12U);
	htimxn->Instance->CCER &= ~(0x0FUL << 4U);
	htimxn->Instance->CCER |= (0x04UL << 4U);
	//C->Low Side PWM Synced with High Side A PWM
	htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR2 |= (0x06UL << 4U);
	htimxn->Instance->CCER &= ~(0x0FUL << 8U);
	htimxn->Instance->CCER |= (0x04UL << 8U);
}

void tripwm::BAlign(){
	//A->Low Side PWM Synced with High Side B PWM
	htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR1 |= (0x06UL << 4U);
	htimxn->Instance->CCER &= ~(0x0FUL << 0U);
	htimxn->Instance->CCER |= (0x04UL << 0U);
	//B->PWM
	htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
	htimxn->Instance->CCMR1 |= (0x06UL << 12U);
	htimxn->Instance->CCER |= (0x05UL << 4U);
	htimxn->Instance->CCER &= ~(0x0AUL << 4U);
	//C->Low Side PWM Synced with High Side B PWM
	htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR2 |= (0x06UL << 4U);
	htimxn->Instance->CCER &= ~(0x0FUL << 8U);
	htimxn->Instance->CCER |= (0x04UL << 8U);
}

void tripwm::CAlign(){
	//A->Low Side PWM is Synced with High Side C PWM
	htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR1 |= (0x06UL << 4U);
	htimxn->Instance->CCER &= ~(0x0FUL << 0U);
	htimxn->Instance->CCER |= (0x04UL << 0U);
	//B->Low Side PWM is Synced with High Side C PWM
	htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
	htimxn->Instance->CCMR1 |= (0x06UL << 12U);
	htimxn->Instance->CCER &= ~(0x0FUL << 4U);
	htimxn->Instance->CCER |= (0x04UL << 4U);
	//C-> PWM
	htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR2 |= (0x06UL << 4U);
	htimxn->Instance->CCER |= (0x05UL << 8U);
	htimxn->Instance->CCER &= ~(0x0AUL << 8U);
}

void tripwm::ABAlign(){
	//A->PWM with polarity A
	htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR1 |= (0x06UL << 4U);
	htimxn->Instance->CCER |= (0x05UL << 0U);
	htimxn->Instance->CCER &= ~(0x0AUL << 0U);
	//B->PWM
	htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
	htimxn->Instance->CCMR1 |= (0x06UL << 12U);
	htimxn->Instance->CCER |= (0x05UL << 4U);
	htimxn->Instance->CCER &= ~(0x0AUL << 4U);
	//C->Low Side PWM Synced with High Side B PWM
	htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR2 |= (0x06UL << 4U);
	htimxn->Instance->CCER &= ~(0x0FUL << 8U);
	htimxn->Instance->CCER |= (0x04UL << 8U);
}

void tripwm::BCAlign(){
	//A->Low Side PWM Synced with High Side B PWM
	htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR1 |= (0x06UL << 4U);
	htimxn->Instance->CCER &= ~(0x0FUL << 0U);
	htimxn->Instance->CCER |= (0x04UL << 0U);
	//B->PWM
	htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
	htimxn->Instance->CCMR1 |= (0x06UL << 12U);
	htimxn->Instance->CCER |= (0x05UL << 4U);
	htimxn->Instance->CCER &= ~(0x0AUL << 4U);
	//C-> PWM
	htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR2 |= (0x06UL << 4U);
	htimxn->Instance->CCER |= (0x05UL << 8U);
	htimxn->Instance->CCER &= ~(0x0AUL << 8U);
}

void tripwm::ACAlign(){
	//A->PWM with polarity A
	htimxn->Instance->CCMR1 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR1 |= (0x06UL << 4U);
	htimxn->Instance->CCER |= (0x05UL << 0U);
	htimxn->Instance->CCER &= ~(0x0AUL << 0U);
	//B->Low Side PWM is Synced with High Side C PWM
	htimxn->Instance->CCMR1 &= ~(0x07UL << 12U);
	htimxn->Instance->CCMR1 |= (0x06UL << 12U);
	htimxn->Instance->CCER &= ~(0x0FUL << 4U);
	htimxn->Instance->CCER |= (0x04UL << 4U);
	//C-> PWM
	htimxn->Instance->CCMR2 &= ~(0x07UL << 4U);
	htimxn->Instance->CCMR2 |= (0x06UL << 4U);
	htimxn->Instance->CCER |= (0x05UL << 8U);
	htimxn->Instance->CCER &= ~(0x0AUL << 8U);
}


tripwm tri(&htim1, 170*MM, 20*k, 0, PWM_CA);

uint16_t mapDC(float var, float min_from, float max_from, uint16_t min_to, uint16_t max_to){
	float perc = (var - min_from)/(max_from - min_from);
	float res = perc*(max_to - min_to)+min_to;
	return res;
}



/*void FMACInit(){
	//X1Buffer is the input sample
	FMAC->X1BUFCFG |= (0x21UL << (0U)); //X1Buffer Base Address the address offset is based on the number of coefficients
	FMAC->X1BUFCFG |= (0x63UL << (8U)); //set max Buffer Size to be 99 Samples
	FMAC->X1BUFCFG |= (0x0UL << (24U)); //Set FULL_WM to 0 because DMA
	//X2Buffer is the coefficient
	FMAC->X2BUFCFG |= (0x00UL << (0U)); //X2Buffer Base Address
	FMAC->X2BUFCFG |= (0x21UL << (8U)); //Filter Coefficient Length = 33
	//Y is the output
	FMAC->YBUFCFG |= (0x85UL << (0U)); // Y Buffer Base address
	FMAC->YBUFCFG |= (0x03UL << (8U)); //Yn buffer is only three words
	FMAC->YBUFCFG |= (0x0UL << (24U)); // Set EMPTY_WM to 0
	FMAC->CR |= (0x01UL << (8U)); //Enables DMARead Requests
}*/



