/*
 * 001_ledtoggle.c
 *
 *  Created on: Jan 6, 2026
 *      Author: preus
 */
#include "stm32f407xx.h"

void delay(void){
	for(uint32_t i = 0; i < 500000; i++);
}


int main(void){



// ---------- LED PUSH PULL CONFIGURATION ----------
//	GPIO_Handle_t GpioLed;
//	GpioLed.pGPIOx = GPIOD;
//	GpioLed.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
//	GpioLed.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
//	GpioLed.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_HIGH;
//	GpioLed.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL;
//	GpioLed.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
//
//
//	GPIO_PeriClkCtrl(GPIOD, ENABLE);
//
//	GPIO_Init(&GpioLed);
//
//	while(1){
//		GPIO_ToggleOutputPin(GPIOD,GPIO_PIN_NO_12);
//		delay();
//	}

//	---------- LED OPEN DRAIN CONFIGURATION (LD3) ----------
//	GPIO_Handle_t GpioLed;
//	GpioLed.pGPIOx = GPIOD;
//	GpioLed.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
//	GpioLed.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_13;
//	GpioLed.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_OPENDRAIN;
//	GpioLed.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_PIN_PU;
//	GpioLed.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OSPEED_HIGH;
//
//	GPIO_PeriClkCtrl(GPIOD, ENABLE);
//
//	GPIO_Init(&GpioLed);
//
//	while(1){
//		GPIO_ToggleOutputPin()
//	}


//	---------- LED WITH PUSHBUTTON (LD3) ----------
	GPIO_Handle_t GpioLed;
	GpioLed.pGPIOx = GPIOD;
	GpioLed.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
	GpioLed.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
	GpioLed.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_HIGH;
	GpioLed.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_OPTYPE_PUSHPULL;
	GpioLed.GPIO_PinConfig.GPIO_PinOPType = GPIO_NO_PUPD;
	GpioLed.GPIO_PinConfig.GPIO_PinOPType = GPIO_PIN_PD;
	GPIO_PeriClkCtrl(GPIOD, ENABLE);

	GPIO_Init(&GpioLed);


	GPIO_Handle_t GpioBtn;
	GpioBtn.pGPIOx = GPIOA;
	GpioBtn.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_INPUT;
	GpioBtn.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
//	GpioBtn.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_HIGH;
//	GpioBtn.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_OPTYPE_PUSHPULL;
	GpioLed.GPIO_PinConfig.GPIO_PinOPType = GPIO_NO_PUPD;

	GPIO_PeriClkCtrl(GPIOA, ENABLE);

	GPIO_Init(&GpioBtn);

	uint8_t btnval, btnvalcurr = 1;

	while(1){
		btnval = GPIO_ReadFromInputPin(GPIOA, GPIO_PIN_NO_0);
		if(btnval != btnvalcurr){
			GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);
		}
		btnvalcurr = GPIO_ReadFromInputPin(GPIOA, GPIO_PIN_NO_0);

//		GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);

		delay();

	}

	return 0;
}
