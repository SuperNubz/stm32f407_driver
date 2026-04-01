/*
 * pers2_interrupt.c
 *
 *  Created on: Mar 27, 2026
 *      Author: preus
 */

#include "stm32f407xx.h"
#include <stdint.h>

void delay(void){
	for(uint32_t i = 0; i < 500000; i++);
}

//void systick_delay_ms(int delay){
//	SYST_CSR_BASEADDR |= (1 << 2);
//
//}

int main(void){

//	// Button
//	GPIO_Handle_t btn;
//	btn.pGPIOx = GPIOA;
//	btn.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_INPUT;
//	btn.GPIO_PinConfig.GPIO_PinNumber =
//
//
//	// LED
//	GPIO_Handle_t led;
//	led.pGPIOx = GPIOD;
//	led.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
//	led.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
//	led.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL;
//	led.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_PIN_PU;
////	led.GPIO_PinConfig.
//
	//	// LED
	//	GPIO_Handle_t led;
	//	led.pGPIOx = GPIOD;
	//	led.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
	//	led.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
	//	led.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL;
	//	led.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_PIN_PU;
	////	led.GPIO_PinConfig.
//	GPIO_PeriClkCtrl(GPIOD, ENABLE);
//
//	GPIO_Init(&led);
//
//	GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);
//
//	while(1){
//
//	}
//
//	return 0;
}
