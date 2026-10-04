/*
 * 009_I2C_master_rx.c
 *
 *  Created on: Oct 4, 2026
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

I2C_Handle_t I2CPin;

void I2C_GPIO_Init(void){
	GPIO_Handle_t I2C_GPIO;

	I2C_GPIO.pGPIOx = GPIOB;
	I2C_GPIO.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_ALTFN;
	I2C_GPIO.GPIO_PinConfig.GPIO_PinAltFuncMode = 4;
	I2C_GPIO.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_OPENDRAIN;
	I2C_GPIO.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_HIGH;
	I2C_GPIO.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_PIN_PU;

	/**************** SCL ****************/
	I2C_GPIO.GPIO_PinConfig.GPIO_PinNumber = 6;
	GPIO_Init(&I2C_GPIO);

	/**************** SDA ****************/
	I2C_GPIO.GPIO_PinConfig.GPIO_PinNumber = 7;
	GPIO_Init(&I2C_GPIO);
}

void I2C_I2C_Init(void){
		I2CPin.pI2Cx = I2C1;
		I2CPin.I2CConfig.Mode = I2C_MODE_MASTER;
		I2CPin.I2CConfig.ClkFreq = 42;
		I2CPin.I2CConfig.MasterMode = I2C_MASTERMODE_STANDARD;
		I2CPin.I2CConfig.CCR = 210;
		I2CPin.I2CConfig.TRISE = 43;
		i2c_init(&I2CPin);
}


int main(void){
	uint8_t addr = 0x55;

	I2C_GPIO_Init();
	I2C_I2C_Init();

	while(1){
//		ESP32Slave sends "Hello World! from ESP32Slave"
		i2c_receive_polling(&I2CPin, 28, addr);
		delay_ms(1000);
	}

	return 0;
}

