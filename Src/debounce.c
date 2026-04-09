#include <stdint.h>
#include "stm32f407xx.h"

volatile uint32_t ms = 0;
volatile uint8_t curr_btn_state = 0;
volatile uint8_t prev_btn_state = 0;
volatile uint32_t btn_pressed;

volatile uint8_t interrupt_state = 0;

void EXTI0_IRQHandler(void){
	interrupt_state = 1;
	btn_pressed = ms;
	GPIO_IRQInterruptConfig(6, DISABLE);
	GPIO_IRQHandling(GPIO_PIN_NO_0);
}

void SysTick_Handler(void){
    ms++;
}

int main(void)
{
    // Button (PA0)
    GPIO_Handle_t btn;
    btn.pGPIOx = GPIOA;
    btn.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_IT_RT;
    btn.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_0;
    btn.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
    GPIO_PeriClkCtrl(GPIOA, ENABLE);
    GPIO_Init(&btn);

    // LED (PD12)
    GPIO_Handle_t led;
    led.pGPIOx = GPIOD;
    led.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
    led.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
    led.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL;
    led.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
    GPIO_PeriClkCtrl(GPIOD, ENABLE);
    GPIO_Init(&led);

    SysTick_NonBlocking_Init();

    GPIO_IRQInterruptConfig(6, ENABLE);

    /*
     * For Polling debounce
     */
//    uint8_t btn_state = 0;
//    uint32_t state_change_time;
//
//    uint8_t last_state = 0;

    /*
     * For Interrupt-based
     */
    uint8_t btnp = 0;

    while(1)
    {
    	/*
    	 * For Interrupt-based
    	 */
    	if(interrupt_state == 1){

        	if((ms - btn_pressed >= 50)){
        		GPIO_IRQInterruptConfig(6, ENABLE);


        		btnp = GPIO_ReadFromInputPin(GPIOA, GPIO_PIN_NO_0);
        		if(btnp){
        			GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);
        		}
        		interrupt_state = 0;
        	}
    	}

    	/*
    	 * Polling debounce method
    	 */
//    	uint8_t curr_btn_state = GPIO_ReadFromInputPin(GPIOA, GPIO_PIN_NO_0);
//
//    	if(curr_btn_state != btn_state){
//    		state_change_time = ms;
//    		btn_state = curr_btn_state;
//    	}
//
//    	if(ms - state_change_time >= 100){
//
//    		if(btn_state != last_state){
//    			last_state = btn_state;
//
//    			if(btn_state == 1)
//    				GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);
//    		}
//    	}
    }
}



