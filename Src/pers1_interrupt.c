/*
 * pers1_interrupt.c
 *
 *  Created on: Mar 12, 2026
 *      Author: preus
 *
 *
 *      About: Turning OFF an LED (PD12) with user button (PA0) using an interrupt
 *      		without using a driver (Bare-metal register level programming)
 */




#include <stdint.h>

// Define Base Address for peripherals
#define RCC_BASEADDR		0x40023800UL		// Register Clock Control Base Addr
#define GPIOD_BASEADDR		0x40020C00UL		// GPIOD Base Addr
#define GPIOA_BASEADDR		0x40020000UL		// GPIOA Base Addr

#define SYSCFG_BASEADDR 	0x40013800UL		// SYSCFG Base Addr
#define EXTI_BASEADDR		0x40013C00UL

// Calculate register addresses
#define AHB1_EN				(RCC_BASEADDR + 0x30UL)		// AHB1 Clock Enable Register
#define GPIOD_OUTPUT_EN		(GPIOD_BASEADDR + 0x00UL)	// GPIOD Output Enable Register (LED12)

// We need to use a volatile here since when turning on and off the LED,
// the value of GPIOD_ODR changes, and we dont have a struct to handle that
// yet.
#define GPIOD_ODR			 (*(volatile uint32_t*)(GPIOD_BASEADDR + 0x14UL))	// GPIOD Output Data Register (LED12)
#define GPIOA_INPUT_EN		(GPIOA_BASEADDR + 0x00UL)	// GPIOA Input Enable Register (Button)
#define GPIOA_IDR			(GPIOA_BASEADDR + 0x10UL)	// GPIOA Input Data Register (Button)

#define APB2_EN				(RCC_BASEADDR + 0x44UL)
#define SYSCFG_EXTICR1		(SYSCFG_BASEADDR + 0x08UL)

#define EXTI_IMR			(EXTI_BASEADDR)
//#define EXTI_EMR			(EXTI_BASEADDR + 0x04UL)
#define EXTI_RTSR			(EXTI_BASEADDR + 0x08UL)
#define EXTI_PR         (*(volatile unsigned int*)(EXTI_BASEADDR + 0x14))

#define NVIC_ISER0      (*(volatile unsigned int*)0xE000E100UL)
#define NVIC_IPR0   (*(volatile uint32_t*)0xE000E400UL)

void delay(void){
	for(uint32_t i = 0; i < 500000; i++);
}


void EXTI0_IRQHandler(void){
    if (EXTI_PR & (1 << 0))
    {
        EXTI_PR |= (1 << 0);   // clear pending flag

        // user code here
        // We use GPIOD_ODR since the program doesn't know the things we declared
        // in the main function.
        GPIOD_ODR &= ~(1 << 12);		// Turn of LED
    }
}

int main(void){
	uint32_t *pAhb1ClkCtrlReg = (uint32_t *) AHB1_EN;
	uint32_t *pPortDModeReg = (uint32_t *) GPIOD_OUTPUT_EN;
//	uint32_t *pPortDOutDataReg = (uint32_t *) GPIOD_ODR;

	// We cannot directly use the GPIOD_ODR since it is already a volatile pointer to
	// a uint32 address. If we use the code above. It will be pointing to a random memory
	// location since you dereference it
	volatile uint32_t *pPortDOutDataReg = (volatile uint32_t*)(GPIOD_BASEADDR + 0x14UL);
	uint32_t *pPortAModeReg = (uint32_t *) GPIOA_INPUT_EN;
	uint32_t *pPortAInDataReg = (uint32_t *) GPIOA_IDR;

	uint32_t *pApb2ClkCtrlReg = (uint32_t *) APB2_EN;
	uint32_t *pSyscfExticr1Reg = (uint32_t *) SYSCFG_EXTICR1;

	uint32_t *pExtiImr = (uint32_t *) EXTI_IMR;
	uint32_t *pExtiRtsr = (uint32_t *) EXTI_RTSR;

	*pAhb1ClkCtrlReg |= (1 << 0);	// Enable clock for GPIOA
	*pAhb1ClkCtrlReg |= (1 << 3);	// Enable clock for GPIOD
	*pApb2ClkCtrlReg |= (1 << 14);	// Enable Clock for Syscfg

	*pPortDModeReg &= 0xF0FFFFFF;	// Rest GPIOD Mode Reg
	*pPortDModeReg |= (1 << 24);	// Enable GPIOD output (LED12)
	*pPortDOutDataReg |= (1 << 12);	//

	*pSyscfExticr1Reg &= ~(0xF << 0);	// Configure PA0 as the input to EXTI0 Line
	*pExtiImr |= (1 << 0);
	*pExtiRtsr |= (1 << 0);

	NVIC_ISER0 |= (1 << 6);

	NVIC_IPR0 &= ~(0xFF << 24);
//	*pPortAModeReg &= 0xF0FFFFFF;
//	*pPortAInDataReg &= (1 << 0);
//	*pPortDOutDataReg |= (1 << 12);

//	while(1){
//
//	}
//	while(1){
//		if((*pPortAInDataReg & (1 << 0)) == 0){
//			*pPortDOutDataReg |= (1 << 12);
////		} else {
////			*pPortDOutDataReg &= ~(1 << 12);     // LED OFF
////		}
//	}
//	}
	return 0;
}
