/*
 * stm32f407xx_spi.c
 *
 *  Created on: Apr 14, 2026
 *      Author: preus
 */

#include <stdio.h>
#include "stm32f407xx_spi.h"

/*
 * @func							-	SPI_PeriClkCtrl
 * @desc							- 	Used for enabling SPI Clock peripheral
 *
 * @param [SPI_RegDef_t *pSPIx]		-	Pointer to SPIx struct definition
 * @param [uint8_t En]				-	Enable or Disable
 *
 * @return							- 	none
 *
 *
 * [note]
 *
 */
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

/*
 * @func							-	SPI_Init
 * @desc							- 	Initializes SPI Peripheral
 *
 * @param [SPI_Handle_t *pSPIHandle]-	Pointer to SPI Peripheral Handle Structure
 *
 * @return							- 	none
 *
 *
 * [note]
 *
 */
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

	// Config DATA FRAME FORMAT (DFF)
	tempreg |= (pSPIHandle->SPIConfig.SPI_DFF << SPI_CR1_DFF);

	// Config SClk SPEED
	tempreg |= (pSPIHandle->SPIConfig.SPI_SclkSpeed << SPI_CR1_BR);

	// Config MASTER OR SLAVE
	tempreg |= pSPIHandle->SPIConfig.SPI_DeviceMode << SPI_CR1_MSTR;

	// Config CLOCK POLARITY
	tempreg |= pSPIHandle->SPIConfig.SPI_CPOL << SPI_CR1_CPOL;

	// Config CLOCK PHASE
	tempreg |= pSPIHandle->SPIConfig.SPI_CPHA << SPI_CR1_CPHA;

	pSPIHandle->pSPIx->CR1 = tempreg;
<<<<<<< HEAD

	// add return here;
	return 0;
=======
>>>>>>> dbc4c6d747755605da6eebb15a48449f43a6de53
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

//void SPI_IRQHandling(SPI_Handle_t *pHandle){
//	if(EXTI->PR & (1 << PinNumber)){
//		EXTI->PR |= (1 << PinNumber);
//	}
//}

/*
 * @func							-	SPI_TransmitData_Polling
 * @desc							- 	Transmits data to a slave peripheral via polling
 *
 * @param [SPI_RegDef_t *pSPIx]		-	Pointer to SPIx struct definition
 * @param [uint8_t *pTxBuffer]		-	Pointer to Data to be transmitted
 * @param [uint32_t len]			-	Length of Data in byte
 *
 * @return							- 	none
 *
 *
 * [note]
 *
 */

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

/*
 * @func							-	SPI_ReceiveData
 * @desc							- 	Receives Data from SPI Slave
 * 										(must use with SPI_TransmitData_Polling)
 *
 * @param [SPI_RegDef_t *pSPIx]		-	Pointer to SPIx struct definition
 * @param [uint8_t *pRxBuffer]		-	Pointer of Data storage
 * @param [uint32_t len]			-	Length of Data in byte
 *
 * @return							- 	none
 *
 *
 * [note]
 *
 */
uint8_t SPI_ReceiveData(SPI_RegDef_t *pSPIx, uint8_t *pRxBuffer, uint32_t len){
	uint8_t dummy_8bit = 0xFF;

	while(len > 0){
		while((pSPIx->SR & (1 << SPI_SR_RXNE)) == RXBUFF_NOT_EMPTY){}
		if((pSPIx->CR1 & (1 << SPI_CR1_DFF)) == SPI_DFF_8BITS){
			*pRxBuffer = pSPIx->DR;
			pRxBuffer++;
			len--;
		} else {
			 uint16_t data = *pRxBuffer;
			 pRxBuffer+=2;
			 len=len-2;
		}
	}

	return 0;
}

/*
 * @func							-	SPI_Transmit_IR
 * @desc							- 	Transmits data to a slave peripheral via interrupt
 *
 * @param [SPI_RegDef_t *pSPIx]		-	Pointer to SPIx struct definition
 * @param [uint8_t *pTxBuffer]		-	Pointer to Data to be transmitted
 * @param [uint32_t len]			-	Length of Data in byte
 *
 * @return							- 	none
 *
 *
 * [note]
 *
 */
uint8_t SPI_Transmit_IR(SPI_RegDef_t *pSPIx, uint8_t *pTxBuffer, uint32_t len){

	// Enable TX interrupt
//	pSPIx->CR2 |= (1 << SPI_CR2_TXEIE);

	SPI_int.len = len;
	SPI_int.data = pTxBuffer;

	if(!(pSPIx->SR & (1 << SPI_SR_BSY))){

//		pSPIx->DR = *pTxBuffer;
		SPI_int.SPI.pSPIx = pSPIx;

		pSPIx->CR2 |= (1 << SPI_CR2_TXEIE);
	}

	return 0;
}


/************************************************************************
 * 																		*
 * 							Other Functions								*
 * 																		*
 ************************************************************************/
void SPI2_IRQHandler(void){
	if(SPI_int.len == 0){
		SPI_int.SPI.pSPIx->CR2 &= ~(1 << SPI_CR2_TXEIE);
		return;
	}
	SPI_int.SPI.pSPIx->DR = *SPI_int.data;
	SPI_int.data++;
	SPI_int.len--;


}

/*
 * @func							-	SPI_PeriphCtrl
 * @desc							- 	Enables SPI Peripheral
 *
 * @param [SPI_RegDef_t *pSPIx]		-	Pointer to SPIx struct definition
 * @param [uint8_t En]				-	Enable or Disable
 *
 * @return							- 	none
 *
 *
 * [note]
 *
 */
void SPI_PeriphCtrl(SPI_RegDef_t *pSPIx, uint8_t En){
	if(En == ENABLE)
		pSPIx->CR1 |= (1 << SPI_CR1_SPE);
	else
		pSPIx->CR1 &= ~(1 << SPI_CR1_SPE);
}

/*
 * @func							-	SPI_SSIConfig
 * @desc							- 	Enables Internal slave select (SSI)
 *
 * @param [SPI_RegDef_t *pSPIx]		-	Pointer to SPIx struct definition
 * @param [uint8_t En]				-	Enable or Disable
 *
 * @return							- 	none
 *
 *
 * [note]
 *
 */


/***********************************************************************************
* OTHER Functions
************************************************************************************/
void SPI_SSIConfig(SPI_RegDef_t *pSPIx, uint8_t En){
	if(En == ENABLE)
		pSPIx->SR |= (1 << SPI_CR1_SSI);
	else
		pSPIx->SR &= ~(1 << SPI_CR1_SSI);
}

/*
 * @func							-	SPI_SSOEConfig
 * @desc							- 	Enables/Disables SS(slave select) output mode
 *
 * @param [SPI_RegDef_t *pSPIx]		-	Pointer to SPIx struct definition
 * @param [uint8_t En]				-	Enable or Disable
 *
 * @return							- 	none
 *
 *
 * [note]
 *
 */
void SPI_SSOEConfig(SPI_RegDef_t *pSPIx, uint8_t En){
	if (En == ENABLE)
		pSPIx->CR2 |= (1 << SPI_CR2_SSOE);
	else
		pSPIx->CR2 &= ~(1 << SPI_CR2_SSOE);
}

/*
 * @func							-	SPI_BSYCheck
 * @desc							- 	Checks SPI Busy Flag
 *
 * @param [SPI_RegDef_t *pSPIx]		-	Pointer to SPIx struct definition
 *
 * @return							- 	True/False
 *
 *
 * [note]
 *
 */
uint8_t SPI_BSYCheck(SPI_RegDef_t *pSPIx){
	if (pSPIx->SR &= (1 << SPI_SR_BSY) == 0)
		return 1;
	else
		return 0;
}
