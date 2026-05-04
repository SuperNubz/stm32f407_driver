/*
 * 005_Spi_tx_test.c
 *
 *  Created on: May 1, 2026
 *      Author: preus
 */
#include "stm32f407xx.h"
#include <string.h>

// PB15 -> SPI2_MOSI
// PB15 -> SPI2_MISO
// PB14 -> SPI2_SCLK
// PB12 -> SPI2_NSS

void SPI2_GPIOInit(void){
	GPIO_Handle_t SPIPins;

	SPIPins.pGPIOx = GPIOB;
	SPIPins.GPIO_PinConfig.GPIO_PinAltFuncMode = 5;
	SPIPins.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_ALTFN;
	SPIPins.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_PUSHPULL; // Open drain is not required for SPI but required for I2C.
	SPIPins.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
	SPIPins.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_HIGH;

	// Initialization
	// SCLK
	SPIPins.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_13;
	GPIO_Init(&SPIPins);

	// MOSI
	SPIPins.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_15;
	GPIO_Init(&SPIPins);

	// MISO
	SPIPins.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_14;
	GPIO_Init(&SPIPins);

	// NSS
	SPIPins.GPIO_PinConfig.GPIO_PinNumber = GPIO_PIN_NO_12;
	GPIO_Init(&SPIPins);
}

void SPI2_Init(void){
	SPI_Handle_t SPIPins;

	SPIPins.pSPIx = SPI2;
	SPIPins.SPIConfig.SPI_DeviceMode = SPI_DEVMODE_MASTER;
	SPIPins.SPIConfig.SPI_BusConfig = SPI_FULL_DUPLEX;
	SPIPins.SPIConfig.SPI_DFF = SPI_DFF_8BITS;
	SPIPins.SPIConfig.SPI_SclkSpeed = SPI_CLK_DIV2;			// Generates 8Mhz Clk
	SPIPins.SPIConfig.SPI_CPOL = CPOL_LOW;
	SPIPins.SPIConfig.SPI_CPHA = CPHA_FIRSTCLK;
	SPIPins.SPIConfig.SPI_SSM = SPI_SSM_EN;					// If you dont use NSS pin, enable SSM

	SPI_Init(&SPIPins);
}

int main(void)
{
	SPI2_GPIOInit();
	SPI2_Init();

	SPI_SSOEConfig(SPI2, ENABLE);

	SPI_PeriphCtrl(SPI2, ENABLE);

	char user_data[] = "Hello World";

	SPI_TransmitData_Polling(SPI2, (uint8_t*)user_data, strlen(user_data));

	return 0;
}
