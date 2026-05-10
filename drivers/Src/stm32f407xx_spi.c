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

uint8_t SPI_Init(SPI_Handle_t *pSPIHandle){
	uint32_t tempreg = 0;

	// Enable Clock for SPI
	SPI_PeriClkCtrl(pSPIHandle->pSPIx, ENABLE);

	// Config SPI Bus Config
	if(pSPIHandle->SPIConfig.SPI_BusConfig == SPI_FULL_DUPLEX){
		tempreg &= ~(1 << SPI_CR1_BIDIMODE);
	} else if (pSPIHandle->SPIConfig.SPI_BusConfig == SPI_HALF_DUPLEX){
		tempreg |= (1 << SPI_CR1_BIDIMODE);
	} else if (pSPIHandle->SPIConfig.SPI_BusConfig == SPI_SIMPLEX_RX){
		tempreg &= ~(1 << SPI_CR1_BIDIMODE);
		tempreg |= (1 << SPI_CR1_RXONLY);
	}

	// Config Data Frame Format (DFF)
	tempreg |= (pSPIHandle->SPIConfig.SPI_DFF << SPI_CR1_DFF);

	// Config SClk Speed
	tempreg |= (pSPIHandle->SPIConfig.SPI_SclkSpeed << SPI_CR1_BR);

	// Config MASTER OR SLAVE
	tempreg |= pSPIHandle->SPIConfig.SPI_DeviceMode << SPI_CR1_MSTR;

	// Config CLOCK POLARITY
	tempreg |= pSPIHandle->SPIConfig.SPI_CPOL << SPI_CR1_CPOL;

	// CONFIG CLOCK PHASE
	tempreg |= pSPIHandle->SPIConfig.SPI_CPHA << SPI_CR1_CPHA;

	pSPIHandle->pSPIx->CR1 = tempreg;

	// add return here;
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

void SPI_IRQInterruptHandling(uint8_t IRQPriority, uint8_t IRQNumber){
	uint8_t irqpos = IRQNumber / 4;
	uint8_t bitpos = IRQNumber % 4;

	uint8_t shift = (bitpos * 8) + 4;

	NVIC_IPR->IPR[irqpos] |= IRQPriority << shift;
}

void SPI_IRQHandling(SPI_Handle_t *pHandle){
//	if(EXTI->PR & (1 << PinNumber)){
//		EXTI->PR |= (1 << PinNumber);
//	}
}

void SPI_TransmitData_Polling(SPI_RegDef_t *pSPIx, uint8_t *pTxBuffer, uint32_t len){
	while(len > 0){
		while((pSPIx->SR & (1 << SPI_SR_TXE)) == TXBUFF_NOT_EMPTY){}
			if((pSPIx->CR1 & (1 << SPI_CR1_DFF)) == SPI_DFF_8BITS){
				pSPIx->DR = *(pTxBuffer);
				pTxBuffer++;
				len--;
			} else {
				uint16_t data = pTxBuffer[0] | (pTxBuffer[1] << 8);
				pSPIx->DR = data;
				pTxBuffer+=2;
				len = len - 2;
			}
		}
}

// MY CODE
uint8_t SPI_ReceiveData(SPI_RegDef_t *pSPIx, uint8_t *pRxBuffer, uint32_t len){

	uint8_t dummy_8bit = 0xFF;
//	uint16_t dummy_16bit = 0xFFFF;


	while(len > 0){
		while((pSPIx->SR & (1 << SPI_SR_RXNE)) == RXBUFF_NOT_EMPTY){}

		if((pSPIx->CR1 & (1 << SPI_CR1_DFF)) == SPI_DFF_8BITS){
//			SPI_TransmitData_Polling(pSPIx, &dummy_8bit, len);
			*pRxBuffer = pSPIx->DR;
			pRxBuffer++;
			len--;
		} else {
//			SPI_TransmitData_Polling(pSPIx, &dummy_8bit, len);
			 uint16_t data = *pRxBuffer;
			 pRxBuffer+=2;
			 len=len-2;
		}
	}

	return 0;
}


// Enable SPI
void SPI_PeriphCtrl(SPI_RegDef_t *pSPIx, uint8_t En){
	if(En == ENABLE)
		pSPIx->CR1 |= (1 << SPI_CR1_SPE);
	else
		pSPIx->CR1 &= ~(1 << SPI_CR1_SPE);
}

void SPI_SSIConfig(SPI_RegDef_t *pSPIx, uint8_t En){
	if(En == ENABLE)
		pSPIx->SR |= (1 << SPI_CR1_SSI);
	else
		pSPIx->SR &= ~(1 << SPI_CR1_SSI);
}

void SPI_SSOEConfig(SPI_RegDef_t *pSPIx, uint8_t En){
	if (En == ENABLE)
		pSPIx->CR2 |= (1 << SPI_CR2_SSOE);
	else
		pSPIx->CR2 &= ~(1 << SPI_CR2_SSOE);
}

uint8_t SPI_BSYCheck(SPI_RegDef_t *pSPIx){
	if (pSPIx->SR &= (1 << SPI_SR_BSY) == 0)
		return 1;
	else
		return 0;
}
