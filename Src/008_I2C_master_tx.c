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
 * 		PB9(SDA)			PIN21(SDA)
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
//	I2C_GPIO.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_PIN_PU;

	/**************** SCL ****************/
	I2C_GPIO.GPIO_PinConfig.GPIO_PinNumber = 6;
	GPIO_Init(&I2C_GPIO);

	/**************** SDA ****************/
	I2C_GPIO.GPIO_PinConfig.GPIO_PinNumber = 9;
	GPIO_Init(&I2C_GPIO);
}

void I2C_I2C_Init(void){
//		I2CPin.pI2Cx = I2C1;
//		I2CPin.I2CConfig.Mode = I2C_MODE_MASTER;
//		I2CPin.I2CConfig.ClkFreq = 16;
//		I2CPin.I2CConfig.MasterMode = I2C_MASTERMODE_STANDARD;
//		I2CPin.I2CConfig.Speed = 100000;
//		I2CPin.I2CConfig.TRISE = 17;

		I2CPin.pI2Cx = I2C1;
		I2CPin.I2CConfig.Mode = I2C_MODE_MASTER;
		I2CPin.I2CConfig.ClkFreq = 16;
		I2CPin.I2CConfig.MasterMode = I2C_MASTERMODE_FAST;
		I2CPin.I2CConfig.Speed = 300000;
//		I2CPin.I2CConfig.TRISE = 6;
		I2CPin.I2CConfig.Duty = 0;


		i2c_init(&I2CPin);
}

void GPIO_I2C_deinit(void){
	GPIO_Handle_t GPIO_I2C;

	GPIO_I2C.pGPIOx = GPIOB;

	GPIO_DeInit(GPIO_I2C.pGPIOx);
}

void reset(void){
	i2c_deinit(&I2CPin);
}


int main(void){
	uint8_t addr = 0x55;
	uint8_t data[] = "HELLO!\n";

	I2C_GPIO_Init();
	I2C_I2C_Init();

	delay_ms(3000);

	extern volatile uint8_t need_restart;
	extern I2C_Data_ir I2C_Data;

	while(1){
//		 Polling-based I2C Transmit
//		i2c_transmit_polling(&I2CPin, strlen((char*)data),data,addr);

				if(need_restart == 1){
					i2c_bus_recovery(&I2CPin);
					need_restart = 0;
					I2C_Data.counter = 0;
				}

		// Interrupt-based I2C Transmit
		i2c_transmit_interrupt(&I2CPin, strlen((char*)data), data, addr);
		delay_ms(1000);
//		if(need_restart == 1){
//			GPIO_I2C_deinit();
//			delay_ms(2000);
//			I2C_GPIO_Init();
//			I2C_I2C_Init();
//			need_restart = 0;
//
//		}
//		uint8_t try = I2C_Data.AF;
//		delay_ms(1000);
	}

	return 0;
}

