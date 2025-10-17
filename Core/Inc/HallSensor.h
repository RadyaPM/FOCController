/*
 * HallSensor.h
 *
 *  Created on: Dec 31, 2024
 *      Author: ASUS
 */

#ifndef INC_HALLSENSOR_H_
#define INC_HALLSENSOR_H_

#include "stm32g431xx.h" //change according to uC used
#include "stm32g4xx_hal.h"

#define HALL_ANGLE_60 1
#define HALL_ANGLE_120 0
#define MM 1000000 //Macros for easier frequency definition ex. 100MHz is 100*M
#define k 1000

#define HALLAGPIOPORT GPIOB
#define HALLAGPIOPIN GPIO_PIN_10
#define HALLBGPIOPORT GPIOA
#define HALLBGPIOPIN GPIO_PIN_1
#define HALLCGPIOPORT GPIOA
#define HALLCGPIOPIN GPIO_PIN_0

#define BEMFAGPIOPORT GPIOC
#define BEMFAGPIOPIN GPIO_PIN_6
#define BEMFBGPIOPORT GPIOC
#define BEMFBGPIOPIN GPIO_PIN_7
#define BEMFCGPIOPORT GPIOC
#define BEMFCGPIOPIN GPIO_PIN_8

class HallSensors{
public:
	HallSensors(TIM_HandleTypeDef *halltim, bool angle, long BASEFREQ, long PSC, GPIO_TypeDef* GPIOporthalla, uint32_t GPIOpinhalla, GPIO_TypeDef *GPIOporthallb, uint32_t GPIOpinhallb, GPIO_TypeDef *GPIOporthallc, uint32_t GPIOpinhallc );
	void init();
	void deinit();
	float speed();
	float RPM;
	float RPMCalc();
	int Step();
	TIM_HandleTypeDef *halltimn;
	bool HallAngle;
	long BASEFREQ_;
	long PSC_;
	GPIO_TypeDef *HALLAPORT, *HALLBPORT, *HALLCPORT;
	uint16_t HALLAPIN, HALLBPIN, HALLCPIN;
	int stepact;
	double convfactor;
	uint32_t internalspd();
	uint32_t speeds;

private:

};

extern void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim);
extern void HAL_FMAC_OutputDataReadyCallback(FMAC_HandleTypeDef *hfmac);
int stepdet(HallSensors* HallSensor);
float RPMcalc(HallSensors* HallSensor);
uint32_t movingavg(uint32_t *arr, uint32_t *sum, int ptr, int len, uint32_t nxtnum);



#endif /* INC_HALLSENSOR_H_ */
