/*
 * 010_ UART_Master_tx.c
 *
 *  Created on: Dec 1, 2026
 *      Author: preus
 */
#include "stm32f407xx.h"

void UART_GPIO_Init(void){
	GPIO_Handle_t UART_GPIO;

	UART_GPIO.pGPIOx = GPIOA;
	UART_GPIO.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_ALTFN;
	UART_GPIO.GPIO_PinConfig.GPIO_PinAltFuncMode = 8;
	UART_GPIO.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL;
	UART_GPIO.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_MEDIUM;
	UART_GPIO.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;

//	UART4 TX
	UART_GPIO.GPIO_PinConfig.GPIO_PinNumber = 0;
	GPIO_Init(&UART_GPIO);

//	UART4 RX
	UART_GPIO.GPIO_PinConfig.GPIO_PinNumber = 1;
	GPIO_Init(&UART_GPIO);
}

void USART_USART_Init(void){
	USART_Handle_t USART;

	USART.USARTConfig.USART_BAUDRATE = 9600;
	USART.USARTConfig.Pclk = 16;
	USART.USARTConfig.USART_WORDLEN = WORDLEN_8;
	USART.USARTConfig.USART_STOP = STOP_1BIT;
	USART.pUSARTx = UART4;

	USART_init(&USART);
}

int main(void){

	UART_GPIO_Init();
	USART_USART_Init();

	uint8_t data[] = "HELLO";
	uint8_t rec[1];

	delay_ms(2000);

	while(1){
//		Sample_Transmit(UART4);
//		USART_transmit_polling(UART4, 5, data);
//		if(rec)
//		Sample_Receive(UART4, rec);
//		delay_ms(500);
		USART_transmit_polling(UART4, sizeof(data), data);

//		Delay doesnt work when using UART. Why?
		delay_ms(2000);
	}

	return 0;
}
