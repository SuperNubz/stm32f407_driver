/*
 * 007_stm_to_arduino.c
 *
 *  Created on: May 10, 2026
 *      Author: preus
 */
#include "stm32f407xx.h"
#include <string.h>

// PA4 - SPI1_NSS
// PA5 - SPI1_SCK
// PA6 - SPI1_MISO
// PA7 - SPI1_MOSI

// PB3 - SCLK
// PB4 - MISO
// PB5 - MOSi
// PA15 - NSS

void SPI_GPIO_Init(void){
	GPIO_Handle_t GPIOPins;

	GPIOPins.pGPIOx = GPIOB;
	GPIOPins.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_ALTFN;
	GPIOPins.GPIO_PinConfig.GPIO_PinAltFuncMode = 5;
	GPIOPins.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL;
	GPIOPins.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
	GPIOPins.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_HIGH;

	// NSS
	GPIOPins.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;		// CH4
	GPIO_Init(&GPIOPins);

	// SCLK
	GPIOPins.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_13;		// CH2
	GPIO_Init(&GPIOPins);

	// MOSI
	GPIOPins.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_15;		// CH3
	GPIO_Init(&GPIOPins);

	// MISO -> We don't need to configure since we only need to send M -> S and not M -> S
	GPIOPins.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_14;		// CH5
	GPIO_Init(&GPIOPins);
}

void SPI_SPI_Init(void){
	SPI_Handle_t SPIPin;

	SPIPin.pSPIx = SPI2;
	SPIPin.SPIConfig.SPI_DeviceMode = SPI_DEVMODE_MASTER;
	SPIPin.SPIConfig.SPI_BusConfig = SPI_FULL_DUPLEX;
	SPIPin.SPIConfig.SPI_SclkSpeed = SPI_CLK_DIV8;
	SPIPin.SPIConfig.SPI_DFF = SPI_DFF_8BITS;
	SPIPin.SPIConfig.SPI_CPOL = CPOL_LOW;
	SPIPin.SPIConfig.SPI_CPHA = CPHA_FIRSTCLK;
	SPIPin.SPIConfig.SPI_SSM = SPI_SSM_DIS;

	SPI_Init(&SPIPin);
}

void BUTTON_init(void){
	GPIO_Handle_t GpioBtn;
	GpioBtn.pGPIOx = GPIOA;
	GpioBtn.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_INPUT;
	GpioBtn.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_0;
	GpioBtn.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_HIGH;
	GpioBtn.GPIO_PinConfig.GPIO_PinOPType = GPIO_NO_PUPD;

	GPIO_Init(&GpioBtn);

}

void LED_init(void){
	GPIO_Handle_t GpioLed;
	GpioLed.pGPIOx = GPIOD;
	GpioLed.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
	GpioLed.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
	GpioLed.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_HIGH;
	GpioLed.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_OPTYPE_PUSHPULL;
	GpioLed.GPIO_PinConfig.GPIO_PinOPType = GPIO_PIN_PD;

	GPIO_Init(&GpioLed);

}

int main(void){

	uint8_t recdata;

	char pressed[] = "Pressed";
	uint8_t len = strlen(pressed);

	uint8_t transmit = 0x7B;
	uint8_t dummy = 0xFF;
	uint8_t dummy2 = 0x83;
	uint8_t dummy3 = 0x53;
	uint8_t dummy_read;

	uint8_t data[len + 1];

	uint8_t try = 20;
	memcpy(&data[1], pressed, len);

	LED_init();
	BUTTON_init();


	SPI_GPIO_Init();
	SPI_SPI_Init();
	SPI_SSOEConfig(SPI2, ENABLE);





	while(1){
		while(GPIO_ReadFromInputPin(GPIOA, GPIO_PIN_NO_0)){
//			GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);
			delay_ms(100);

			SPI_PeriphCtrl(SPI2, ENABLE);

			SPI_TransmitData_Polling(SPI2, &transmit, 1);
			SPI_ReceiveData(SPI2, &dummy_read, 1);

			SPI_TransmitData_Polling(SPI2, &dummy, 1);

			SPI_ReceiveData(SPI2, &recdata, 1);

//			SPI_TransmitData_Polling(SPI2, &dummy2, 1);
//
//			SPI_ReceiveData(SPI2, &recdata, 1);
//
//			SPI_TransmitData_Polling(SPI2, &dummy3, 1);
//
//			SPI_ReceiveData(SPI2, &recdata, 1);


			while(SPI_BSYCheck(SPI2))

			SPI_PeriphCtrl(SPI2, DISABLE);
		}
	}

	return 0;
}

