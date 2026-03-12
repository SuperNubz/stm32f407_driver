/*
 * pers1_interrupt.c
 *
 *  Created on: Mar 12, 2026
 *      Author: preus
 */


#include <stdint.h>

// Define Base Address for peripherals
#define RCC_BASEADDR		0x40023800UL
#define GPIOD_BASEADDR		0x40020C00UL
#define GPIOA_BASEADDR		0x40020000UL


// Calculate register addresses
#define AHB1_EN				(RCC_BASEADDR + 0x30UL)
#define GPIOD_OUTPUT_EN		(GPIOD_BASEADDR + 0x00UL)	// LED12
#define GPIOD_ODR			(GPIOD_BASEADDR + 0x14UL)	// LED12
#define GPIOA_INPUT_EN		(GPIOA_BASEADDR + 0x00UL)	// SWITCH1
#define GPIOA_IDR			(GPIOA_BASEADDR + 0x10UL)

void delay(void){
	for(uint32_t i = 0; i < 500000; i++);
}

int main(void){
	uint32_t *pClkCtrlReg = (uint32_t *) AHB1_EN;
	uint32_t *pPortDModeReg = (uint32_t *) GPIOD_OUTPUT_EN;
	uint32_t *pPortDOutDataReg = (uint32_t *) GPIOD_ODR;
	uint32_t *pPortAModeReg = (uint32_t *) GPIOA_INPUT_EN;
	uint32_t *pPortAInDataReg = (uint32_t *) GPIOA_IDR;

	*pClkCtrlReg |= (1 << 0);	// Enable clock for GPIOA
	*pClkCtrlReg |= (1 << 3);	// Enable clock for GPIOD


	*pPortDModeReg &= 0xF0FFFFFF;
	*pPortDModeReg |= (1 << 24);
	*pPortDOutDataReg |= (1 << 12);

//	*pPortAModeReg &= 0xF0FFFFFF;
//	*pPortAInDataReg &= (1 << 0);

	while(1){
		if((*pPortAInDataReg & (1 << 0)) == 0){
			*pPortDOutDataReg |= (1 << 12);
		} else {
			*pPortDOutDataReg &= ~(1 << 12);     // LED OFF
		}
	}
}
