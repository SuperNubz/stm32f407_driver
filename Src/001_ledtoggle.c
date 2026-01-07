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
	GPIO_Handle_t GpioLed;
	GpioLed.pGPIOx = GPIOD;
	GpioLed.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
	GpioLed.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_13;
	GpioLed.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_OPENDRAIN;
	GpioLed.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_PIN_PU;
	GpioLed.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OSPEED_HIGH;

	GPIO_PeriClkCtrl(GPIOD, ENABLE);

	GPIO_Init(&GpioLed);

	while(1){
		GPIO_ToggleOutputPin()
	}

	return 0;
}
