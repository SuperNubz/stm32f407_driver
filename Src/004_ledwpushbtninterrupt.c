/*
 * pers2_interrupt.c
 *
 *  Created on: Mar 27, 2026
 *      Author: preus
 */

#include "stm32f407xx.h"
#include <stdint.h>

void EXTI0_IRQHandler(void){
	GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);
	GPIO_IRQHandling(GPIO_PIN_NO_0);
}


int main(void){

//	User Button
	GPIO_Handle_t btn;
	btn.pGPIOx = GPIOA;
	btn.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_IT_RFT;
	btn.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_0;
	btn.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL;
	btn.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_HIGH;


	// Onboard LED
	GPIO_Handle_t led;
	led.pGPIOx = GPIOD;
	led.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
	led.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
	led.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL;
	led.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_PIN_PU;


	GPIO_PeriClkCtrl(GPIOD, ENABLE);

	GPIO_Init(&led);
	GPIO_Init(&btn);

	GPIO_IRQInterruptConfig(6, ENABLE);

	while(1){

	}

	return 0;
}
