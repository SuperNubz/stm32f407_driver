/*
 * delay.c
 *
 *  Created on: Apr 4, 2026
 *      Author: preus
 */


/*
 * pers2_interrupt.c
 *
 *  Created on: Mar 27, 2026
 *      Author: preus
 */

#include "stm32f407xx.h"
#include <stdint.h>

volatile uint32_t ms = 0;

void SysTick_Handler(void){
	ms++;
}

int main(void){

	// Onoard LED
	GPIO_Handle_t led;
	led.pGPIOx = GPIOD;
	led.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
	led.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
	led.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL;
	led.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_PIN_PU;

	GPIO_PeriClkCtrl(GPIOD, ENABLE);

	GPIO_Init(&led);

	uint32_t prev_ms = 0;
	uint32_t curr_ms = 0;

	SysTick_NonBlocking_Init();

	while(1){
		curr_ms = ms;
		if(curr_ms - prev_ms >= 500){
			GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);
			prev_ms = curr_ms;
		}
// Below is an example of the blocking delay delay_ms()
//		GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);
//		delay_ms(2000);
	}

	return 0;
}
