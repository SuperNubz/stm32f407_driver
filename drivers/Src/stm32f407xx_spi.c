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
