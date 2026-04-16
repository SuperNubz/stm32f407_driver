/*
 * stm32f407xx_spi.c
 *
 *  Created on: Apr 14, 2026
 *      Author: preus
 */

#include <stdio.h>
#include "stm32f407xx_spi.h"



void SPI_PeriClkCtrl(SPI_RegDef_t *pSPIx, uint8_t En){
	if(En == ENABLE){
		if(pSPIx == SPI1) SPI1_PCLK_EN();
		else if (pSPIx == SPI2) SPI2_PCLK_EN();
		else if (pSPIx == SPI3) SPI3_PCLK_EN();
		else if (pSPIx == SPI4) SPI4_PCLK_EN();
		else if (pSPIx == SPI5) SPI5_PCLK_EN();
		else if (pSPIx == SPI6) SPI6_PCLK_EN();
	} else if (En == DISABLE){
		if(pSPIx == SPI1) SPI1_PCLK_DIS();
		else if (pSPIx == SPI2) SPI2_PCLK_DIS();
		else if (pSPIx == SPI3) SPI3_PCLK_DIS();
		else if (pSPIx == SPI5) SPI4_PCLK_DIS();
		else if (pSPIx == SPI5) SPI5_PCLK_DIS();
		else if (pSPIx == SPI6) SPI6_PCLK_DIS();
	}
}

void SPI_IRQInterruptConfig(uint8_t IRQNumber, uint8_t En){
	// Processor Specific
	uint8_t temp = IRQNumber % 32;

	if(En == ENABLE){
		if(IRQNumber <= 31 && IRQNumber >= 0){
			// Program ISER0 Register
			NVIC_ISER->ISER[0] |= (1 << (IRQNumber % 32));
		} else if (IRQNumber > 31 && IRQNumber <= 63){
			// Program ISER1 Register
			NVIC_ISER->ISER[1] |= (1 << temp);
		} else if (IRQNumber > 63 && IRQNumber <= 88){
			NVIC_ISER->ISER[2] |= (1 << temp);
		}
	} else if (En == DISABLE){
		if(IRQNumber <= 31 && IRQNumber >= 0){
					// Program ICER0 Register
			NVIC_ICER->ICER[0] |= (1 << temp);
		} else if (IRQNumber > 31 && IRQNumber <= 63){
					// Program ICER1 Register
			NVIC_ICER->ICER[1] |= (1 << temp);
		} else if (IRQNumber > 63 && IRQNumber <= 88){
			NVIC_ICER->ICER[2] |= (1 << temp);
		}
	}
}
