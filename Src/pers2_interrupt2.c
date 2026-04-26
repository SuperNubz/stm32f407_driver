/*
 * pers2_interrupt2.c
 *
 *  Created on: Mar 22, 2026
 *      Author: PManulat
 */

#include "stm32f407xx.h"

void EXTI0_IRQHandler(void){
	GPIO_IRQHandling(GPIO_PIN_NO_0);

        // user code here
        // We use GPIOD_ODR since the program doesn't know the things we declared
        // in the main function.
		GPIO_ToggleOutputPin(GPIOD, 12);
    }


int main(void){

	GPIO_Handle_t GpioLed;
	GPIO_Handle_t GpioBtn;

	GpioLed.pGPIOx = GPIOD;
	GpioLed.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
	GpioLed.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
	GpioLed.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL;

	GpioBtn.pGPIOx = GPIOA;
//	GpioBtn.GPIO_PinConfig->GPIO_PinAltFuncMode = GPIO_MODE_IT_FT;
	GpioBtn.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_IT_FT;
	GpioBtn.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_0;

	GPIO_PeriClkCtrl(GpioLed.pGPIOx, ENABLE);
	GPIO_PeriClkCtrl(GpioBtn.pGPIOx, ENABLE);

	GPIO_Init(&GpioLed);
	GPIO_Init(&GpioBtn);

	GPIO_IRQInterruptConfig(6, ENABLE);



//	GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);

//	while(1){
//		if(GPIO_ReadFromInputPin(GPIOA, 0)){
//			GPIO_ToggleOutputPin(GPIOD, 12);
//		}
//	}

	return 0;
}
