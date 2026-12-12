/*
 * stm32f407xx_usart.h
 *
 *  Created on: Nov 29, 2026
 *      Author: preus
 */

#include "stm32f407xx.h"
#include <stm32f407xx_gpio.h>

#ifndef STM32F407XX_USART_H_
#define STM32F407XX_USART_H_

#define IRQ_UART4 52
#define IRQ_UART5 53

typedef struct{
	USART_RegDef_t *pUSARTx;
	uint32_t len;
	uint8_t *data;
	bool transmit;
} USART_Data;

typedef struct{
	uint16_t DIV_MANTISSA;
	uint8_t DIV_FRACTION;
} USART_BRR;

typedef struct{
	uint8_t USART_WORDLEN;
	uint8_t USART_STOP;
//	USART_BRR USART_BAUDRATE;
	uint32_t USART_BAUDRATE;
	uint8_t Pclk;

} USART_Config_t;

typedef struct{
	USART_RegDef_t *pUSARTx;
	USART_Config_t USARTConfig;

} USART_Handle_t;


typedef enum{
	WORDLEN_8 = 0,
	WORDLEN_9 = 9,
}USART_Wordlen_t;

typedef enum{
	STOP_1BIT = 0,
	STOP_0_5BIT = 1,
	STOP_2BIT = 2,
	STOP_1_5BIT = 3,

}USART_Stop_t;

void Sample_Transmit();
void USART_init(USART_Handle_t *pUSARTHandle);
void USART_transmit_polling(USART_RegDef_t *pUSARTx, uint32_t len, uint8_t *data);
void USART_transmit_interrupt(USART_RegDef_t *pUSARTx, uint32_t len, uint8_t *data);
void USART_receive_polling(USART_RegDef_t *pUSARTx, uint32_t len, uint8_t *data);
void UART_IRQConfig(uint8_t IRQNumber, uint8_t En);
void Sample_Receive(USART_RegDef_t *pUSARTx, uint8_t *data);


#endif /* STM32F407XX_USART_H_ */
