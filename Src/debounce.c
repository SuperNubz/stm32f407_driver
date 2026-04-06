/*
 * debounce.c
 *
 *  Created on: Apr 6, 2026
 *      Author: preus
 */

#include "stm32f407xx.h"
#include <stdint.h>

volatile uint8_t btn_state = 0;
volatile uint8_t state_cnt = 0;
volatile uint32_t ms = 0;

void EXTI0_IRQHandler(void){
	GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);
	if(btn_state == 0){
		btn_state = 1;
	} else if(btn_state == 1){
		btn_state = 0;
	}
	GPIO_IRQHandling(GPIO_PIN_NO_0);
}

void SysTick_Handler(void){
	ms++;
}

int main(void){

//	User Button
	GPIO_Handle_t btn;
	btn.pGPIOx = GPIOA;
	btn.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_IT_RT;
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

//	GPIO_IRQInterruptConfig(6, ENABLE);

	SysTick_NonBlocking_Init();

	volatile uint32_t curr_ms = ms;
	volatile uint32_t prev_ms = 0;

	while(1){
//		GPIO_IRQInterruptConfig(6, ENABLE);
		if(btn_state == 1){
//			GPIO_IRQInterruptConfig(6, DISABLE);
			if(curr_ms - prev_ms >= 100){
				if(btn_state == 1){
					btn_state = 1;
				} else if (btn_state == 0){
					btn_state = 0;
				}
			prev_ms = curr_ms;
			curr_ms = ms;
			}
		}
	}

	return 0;
}
