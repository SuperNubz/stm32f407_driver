/*
 * pers4_i2c.c
 *
 *  Created on: May 24, 2026
 *      Author: preus
 */
#include "stm32f407xx.h"
#include <string.h>

/* STM32F407(Master) -> ESP32Devkitv1(slave)
 *
 *  	PB6(SCL)			PIN22(SCL)
 * 		PB7(SDA)			PIN21(SDA)
 *
 */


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
	uint8_t data[] = "HELLO!\n";

	I2C_GPIO_Init();
	I2C_I2C_Init();

	while(1){
		// Polling-based I2C Transmit
//		i2c_transmit_polling(&I2CPin, strlen((char*)data),data,addr);

		// Interrupt-based I2C Transmit
		i2c_transmit_interrupt(&I2CPin, strlen((char*)data), data, addr);
		delay_ms(1000);
	}

	return 0;
}

