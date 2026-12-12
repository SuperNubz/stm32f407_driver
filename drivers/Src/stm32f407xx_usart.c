/*
 * stm32f407xx_usart.c
 *
 *  Created on: Nov 29, 2026
 *      Author: preus
 */

#include "stm32f407xx_usart.h"
#include <stdint.h>
#include <math.h>

/*
 * Sample Transmitter
 */
void USART_PeriClkCtrl(USART_RegDef_t *pUSARTx, uint8_t En){
	if (En == ENABLE){
		if(pUSARTx == UART4){
			UART4_PCLK_EN();
		} else if(pUSARTx == UART5){
			UART5_PCLK_EN();
		} else if (pUSARTx == USART1){
			USART1_PCLK_EN();
		} else if (pUSARTx == USART2){
			USART2_PCLK_EN();
		} else if (pUSARTx == USART3){
			USART3_PCLK_EN();
		} else if (pUSARTx == USART6){
			USART6_PCLK_EN();
		}
	} else if (En == DISABLE){
		if(pUSARTx == UART4){
			UART4_PCLK_DIS();
		} else if(pUSARTx == UART5){
			UART5_PCLK_DIS();
		} else if (pUSARTx == USART1){
			USART1_PCLK_DIS();
		} else if (pUSARTx == USART2){
			USART2_PCLK_DIS();
		} else if (pUSARTx == USART3){
			USART3_PCLK_DIS();
		} else if (pUSARTx == USART6){
			USART6_PCLK_DIS();
		}
	}
}

void Sample_Transmit(USART_RegDef_t *pUSARTx){
	//Enable Peripheral Clock
	USART_PeriClkCtrl(pUSARTx, ENABLE);

	// Enable the USART by writing a to UE bit in CR1
	pUSARTx->CR1 |= BIT(USART_CR1_UE);

	// define the word length via the M bit in CR1
	pUSARTx->CR1 &= ~(1 << USART_CR1_M);

	// program the number of stop bits CR2
	pUSARTx->CR2 &= ~(1 << USART_CR2_STOP);

	// select the desired baud rate using BRR register
	pUSARTx->BRR = 0x0683;

	// set the TE bit in USART_CR1 to send an idle frame as first transmission
	pUSARTx->CR1 |= BIT(USART_CR1_TE);

	while (!(pUSARTx->SR & (1U << USART_SR_TXE))) {
	    // Wait until transmit data register is empty
	}

	// write data to send in the DR reg
	pUSARTx->DR = 0x52;

}

void USART_init(USART_Handle_t *pUSARTHandle){
	uint32_t tempCR1 = 0;
	uint32_t tempCR2 = 0;
	uint32_t tempBRR = 0;

	//Enable Peripheral Clock
	USART_PeriClkCtrl(pUSARTHandle->pUSARTx, ENABLE);

	// Enable the USART
	tempCR1 |= BIT(USART_CR1_UE);

	// Define word length
	if(pUSARTHandle->USARTConfig.USART_WORDLEN == WORDLEN_8){
		tempCR1 &= ~(1 << USART_CR1_M);
	} else if (pUSARTHandle->USARTConfig.USART_WORDLEN == WORDLEN_9){
		tempCR1 |= (1 << USART_CR1_M);
	}

	// Define Stop Bit
	tempCR2 |= (pUSARTHandle->USARTConfig.USART_STOP << USART_CR2_STOP);

	// Select the desired baud rate using BRR register
//	tempBRR |= (pUSARTHandle->USARTConfig.USART_BAUDRATE.DIV_FRACTION << 0);
//	tempBRR |= (pUSARTHandle->USARTConfig.USART_BAUDRATE.DIV_MANTISSA << 4);
//	tempBRR = pUSARTHandle->USARTConfig.USART_BAUDRATE;

	uint16_t mantissa;
	uint32_t div;
	uint32_t div2;

	uint32_t temp;
	temp = (((pUSARTHandle->USARTConfig.Pclk * 1000000) * 100) / (16 * pUSARTHandle->USARTConfig.USART_BAUDRATE)) ;
	mantissa = temp / 100;

	div = (((temp % 100) * 16) + 50) / 100;

	tempBRR |= (mantissa << USART_BRR_DIV_MANTISSA);
	tempBRR |= (div << USART_BRR_DIV_FRACTION);
	pUSARTHandle->pUSARTx->BRR = tempBRR;



	pUSARTHandle->pUSARTx->BRR = tempBRR;
	pUSARTHandle->pUSARTx->CR2 = tempCR2;
	pUSARTHandle->pUSARTx->CR1 = tempCR1;

}

void USART_transmit_polling(USART_RegDef_t *pUSARTx, uint32_t len, uint8_t *data)
{

	uint32_t dummy;

	// set the TE bit in USART_CR1 to send an idle frame as first transmission
	pUSARTx->CR1 |= BIT(USART_CR1_TE);

	for(int i = 0; i < len; i++){
		while(!(pUSARTx->SR & (1 << USART_SR_TXE)));
		pUSARTx->DR = data[i];
	}

	// Wait until TC = 1 which indicates that the transmission of the last
	// frame is complete.
	while(!(pUSARTx->SR & (1 << USART_SR_TC)));

	// Clear the TC bit
	dummy = pUSARTx->SR;
//	pUSARTx->DR = 0;
	//
}

USART_Data usart;

void UART_IRQConfig(uint8_t IRQNumber, uint8_t En){
	uint8_t number;
	uint8_t pos;

	pos = IRQNumber / 32;
	number = IRQNumber % 32;

	if(En == ENABLE){
	NVIC_ISER->ISER[pos] |= (1 << number);
	}
	else if (En == DISABLE){
	NVIC_ISER->ISER[pos] &= ~(1 << number);
	}

}

void USART_transmit_interrupt(USART_RegDef_t *pUSARTx, uint32_t len, uint8_t *data){

	uint32_t tempCR1 = 0;

	if(usart.len <= 0){
		UART_IRQConfig(IRQ_UART4, ENABLE);
		usart.len = len;
		usart.data = data;
		usart.transmit = true;
	}



	// Enable TXE, TCIE,
	tempCR1 |= (1 << USART_CR1_TXEIE);
//	tempCR1 |= (1 << USART_CR1_TCIE);

	tempCR1 |= (1 << USART_CR1_TE);
	pUSARTx->CR1 |= tempCR1;
//	usart.pUSARTx->CR1 |= (1 << USART_CR1_TE);
	usart.pUSARTx = pUSARTx;


}

void USART_receive_polling(USART_RegDef_t *pUSARTx, uint32_t len, uint8_t *data){
	pUSARTx->CR1 |= (1 << USART_CR1_RE);

	for(int i = 0; i < len; i++){
		while(!(pUSARTx->SR & (1 << USART_SR_RXNE))){}
		data[i] = pUSARTx->DR;
	}

}

void Sample_Receive(USART_RegDef_t *pUSARTx, uint8_t *data){
	// Enable the USART by writing the UE bit in USART_CR1 register to 1.
	pUSARTx->CR1 |= (1 << USART_CR1_UE);

	// Program the M bit in USART_CR1 to 8 bit
	pUSARTx->CR1 &= ~(1 << USART_CR1_M);

	// Program the number of stop bits in USART_CR2
	pUSARTx->CR2 &= ~(1 << USART_CR2_STOP);

	// Select the desired baud rate using the baud rate register USART_BRR
	pUSARTx->BRR = 0x0683;

	// Set the Re bit USART_CR1. This enables the receiver which begins searching for a start bit.
	pUSARTx->CR1 |= (1 << USART_CR1_RE);

	*data = (uint8_t)pUSARTx->DR;
}

void UART4_IRQHandler(){
	if(usart.transmit == true){
		if((usart.pUSARTx->SR & (1 << USART_SR_TXE)) && usart.len > 0){
			usart.pUSARTx->DR = *(usart.data);
			usart.len--;
			usart.data++;

		} else if ((usart.len == 0) && (usart.pUSARTx->SR & (1 << USART_SR_TC))){
			UART_IRQConfig(IRQ_UART4, DISABLE);
			usart.pUSARTx->CR1 &= ~(1 << USART_CR1_TXEIE);
			usart.pUSARTx->CR1 &= ~(1 << USART_CR1_TE);
			usart.transmit = false;
		}
	}
}
