/*
 * stm32f407xx_i2c.h
 *
 *  Created on: May 22, 2026
 *      Author: preus
 */
#include "stm32f407xx.h"

#ifndef STM32F407XX_I2C_H_
#define STM32F407XX_I2C_H_

typedef struct{
	uint8_t ClkFreq;


}I2C_Config_t;

typedef struct{
	I2C_RegDef_t *pI2Cx;
	I2C_Config_t I2CConfig;
}I2C_Handle_t;


//typedef enum{
//	2MHZ = 2,
//
//} I2C_ClkFreq_t;



void i2c_periph_clk_en(I2C_RegDef_t *pI2C, uint8_t En);
void i2c_init_basic(I2C_Handle_t *pI2CHandle);
void i2c_transmit_polling(I2C_RegDef_t *pI2Cx, uint8_t len, uint8_t *data, uint8_t addr);

#endif /* STM32F407XX_I2C_H_ */
