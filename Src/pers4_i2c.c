/*
 * pers4_i2c.c
 *
 *  Created on: May 24, 2026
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

	//SCL
	I2C_GPIO.GPIO_PinConfig.GPIO_PinNumber = 6;
	GPIO_Init(&I2C_GPIO);

	//SDA
	I2C_GPIO.GPIO_PinConfig.GPIO_PinNumber = 7;
	GPIO_Init(&I2C_GPIO);

//	I2C_Handle_t I2CPin;
//	I2CPin.pI2Cx = I2C1;
//
//	I2CPin.I2CConfig.Mode = I2C_MODE_MASTER;
//	I2CPin.I2CConfig.ClkFreq = 2;
//	I2CPin.I2CConfig.MasterMode = I2C_MASTERMODE_STANDARD;
//	I2CPin.I2CConfig.CCR = 10;
//	I2CPin.I2CConfig.TRISE = 3;

//	i2c_init(&I2CPin);
//	i2c_init_basic(&I2CPin);
}

void I2C_I2C_Init(void){

		I2CPin.pI2Cx = I2C1;

		I2CPin.I2CConfig.Mode = I2C_MODE_MASTER;
		I2CPin.I2CConfig.ClkFreq = 42;
		I2CPin.I2CConfig.MasterMode = I2C_MASTERMODE_STANDARD;
		I2CPin.I2CConfig.CCR = 210;
		I2CPin.I2CConfig.TRISE = 43;
		i2c_init(&I2CPin);
//		i2c_init_basic(&I2CPin);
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

uint8_t some_data[] = "HELLO!\n";

int main(void){
	uint8_t addr = 0x55;
	uint8_t data = 30;

	LED_init();
	BUTTON_init();


	I2C_GPIO_Init();
	I2C_I2C_Init();

	uint8_t btnval, btnvalcurr = 1;

//	i2c_transmit_polling(I2C1, 1, &data, addr);
//	i2c_transmit_polling(&I2CPin, strlen((char*)some_data),some_data,addr);
//	i2c_disable(I2C1);
	while(1){

//		i2c_transmit_polling(I2C1, 1, &data, addr);
//
//		btnval = GPIO_ReadFromInputPin(GPIOA, GPIO_PIN_NO_0);
//		if(btnval != btnvalcurr){
//			GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);
//			i2c_transmit_polling(I2C1, 1, &data, addr);
//		}
//		btnvalcurr = GPIO_ReadFromInputPin(GPIOA, GPIO_PIN_NO_0);

//		i2c_disable(I2C1);

//		while(GPIO_ReadFromInputPin(GPIOA,GPIO_PIN_NO_0)){
//		delay_ms(1000);
//		GPIO_ToggleOutputPin(GPIOD, GPIO_PIN_NO_12);

//		i2c_transmit_polling(&I2CPin, strlen((char*)some_data),some_data,addr);
		i2c_transmit_interrupt(&I2CPin, strlen((char*)some_data),some_data,addr);

//		i2c_disable(I2C1);
		delay_ms(1000);
//		}
	}

	return 0;
}

