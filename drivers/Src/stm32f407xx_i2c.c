/*
 * stm32f407xx_i2c.c
 *
 *  Created on: May 22, 2026
 *      Author: preus
 */
#include "stm32f407xx_i2c.h"


void i2c_periph_clk_en(I2C_RegDef_t *pI2C, uint8_t En){
	if(pI2C == I2C1){
		I2C1_PCLK_EN();
	} else if (pI2C == I2C2){
		I2C2_PCLK_EN();
	} else if (pI2C == I2C3){
		I2C3_PCLK_EN();
	}
}

void i2c_init(I2C_Handle_t *pI2CHandle){
	uint32_t temp = 0;

	if(pI2CHandle->I2CConfig.Mode == I2C_MODE_MASTER){
		temp |=
	}
}

void i2c_init_basic(I2C_Handle_t *pI2CHandle){
	i2c_periph_clk_en(pI2CHandle->pI2Cx, ENABLE);


	/* Program the peripheral input clk in I2C_CR2 register */
	// Use 2MHZ Clk Freq
	pI2CHandle->pI2Cx->CR2 |= (2 << I2C_CR2_FREQ_MSK);

	/* Configure Clock Control Register */
	// Select as Standard Mode
	pI2CHandle->pI2Cx->CCR |= (0 << I2C_CCR_FS_MSK);

	// Select CCR
	pI2CHandle->pI2Cx->CCR |= (0xA << I2C_CCR_CCR_MSK);

	/* Configure rise time */
	pI2CHandle->pI2Cx->TRISE |= (3 << 0);

	/* Program I2C_CR1 to enable peripheral */
	// Enable peripheral
	pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_PE_MSK);

	// Generate a start condition
	pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_START_MSK);

}

void i2c_transmit_polling(I2C_RegDef_t *pI2Cx, uint8_t len, uint8_t *data, uint8_t addr){

	// Wait until Start condition is generated
	while(!(pI2Cx->SR1 & (1 << I2C_SR1_SB_MSK))){}

	// Send the I2C address
	pI2Cx->DR = (addr << 1) | 0;

	i2c_periph_clk_en(pI2Cx, DISABLE);
}
