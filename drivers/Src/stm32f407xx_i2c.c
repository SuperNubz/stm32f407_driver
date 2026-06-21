/*
 * stm32f407xx_i2c.c
 *
 *  Created on: May 22, 2026
 *      Author: preus
 */
#include "stm32f407xx_i2c.h"


void i2c_periph_clk_en(I2C_RegDef_t *pI2C, uint8_t En){
	if(En == ENABLE){
		if(pI2C == I2C1){
			I2C1_PCLK_EN();
		} else if (pI2C == I2C2){
			I2C2_PCLK_EN();
		} else if (pI2C == I2C3){
			I2C3_PCLK_EN();
		}
	} else if (En == DISABLE){
		if(pI2C == I2C1){
			I2C1_PCLK_DIS();
		} else if (pI2C == I2C2){
			I2C2_PCLK_DIS();
		} else if (pI2C == I2C3){
			I2C3_PCLK_DIS();
		}
	}
}

void i2c_init(I2C_Handle_t *pI2CHandle){
	uint32_t tempCR1 = 0;
	uint32_t tempCR2 = 0;
	uint32_t tempCCR = 0;
	uint32_t tempTRISE = 0;

	i2c_periph_clk_en(pI2CHandle->pI2Cx, ENABLE);

	if(pI2CHandle->I2CConfig.Mode == I2C_MODE_MASTER){
		// Set the Peripheral Input Clk
		tempCR2 |= (pI2CHandle->I2CConfig.ClkFreq << I2C_CR2_FREQ );
		// Select Mode (Sm/Fm)
		tempCCR &= ~(1 << I2C_CCR_FS);
		tempCCR &= ~(1 << I2C_CCR_CCR);
		if(pI2CHandle->I2CConfig.MasterMode == I2C_MASTERMODE_STANDARD){
			tempCCR |= (I2C_MASTERMODE_STANDARD << I2C_CCR_FS);
			// Populate Clock Control Register (CCR)
			tempCCR |= (pI2CHandle->I2CConfig.CCR << I2C_CCR_CCR);
		} else if (pI2CHandle->I2CConfig.MasterMode == I2C_MASTERMODE_FAST){
			tempCCR |= (I2C_MASTERMODE_FAST << I2C_CCR_FS);
			 // If duty = 0:

			// If Duty = 1:

		}
		// Configure Rise Time (TRISE)
		tempTRISE |= (pI2CHandle->I2CConfig.TRISE << I2C_TRISE);

		// Clear PE and Start Condition bits
		tempCR1 &= (1 << I2C_CR1_PE);
		tempCR1 &= (1 << I2C_CR1_START);

		// Enable Peripheral
		tempCR1 |= (1 << I2C_CR1_PE);
		// Generate start condition
		tempCR1 |= (1 << I2C_CR1_START);
	}

	pI2CHandle->pI2Cx->CR2 = tempCR2;
	pI2CHandle->pI2Cx->CCR = tempCCR;
	pI2CHandle->pI2Cx->TRISE = tempTRISE;
	pI2CHandle->pI2Cx->CR1 = tempCR1;

//	pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_START);

}

void i2c_init_basic(I2C_Handle_t *pI2CHandle){
	i2c_periph_clk_en(pI2CHandle->pI2Cx, ENABLE);


	/* Program the peripheral input clk in I2C_CR2 register */
	// Use 2MHZ Clk Freq
	pI2CHandle->pI2Cx->CR2 |= (2 << I2C_CR2_FREQ);

	/* Configure Clock Control Register */
	// Select as Standard Mode
	pI2CHandle->pI2Cx->CCR |= (0 << I2C_CCR_FS);

	// Select CCR
	pI2CHandle->pI2Cx->CCR |= (0xA << I2C_CCR_CCR);

	/* Configure rise time */
	pI2CHandle->pI2Cx->TRISE |= (3 << 0);

	/* Program I2C_CR1 to enable peripheral */
	// Enable peripheral
	pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_PE);

	// Generate a start condition
	pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_START);

}

void i2c_transmit_polling(I2C_RegDef_t *pI2Cx, uint8_t len, uint8_t *data, uint8_t addr){

	// Wait until Start condition is generated
	while(!(pI2Cx->SR1 & (1 << I2C_SR1_SB))){}

	// Send the I2C address
	pI2Cx->DR = ((addr << 1) | 0) | (1 << 8);

	// Disable the peripheral
//	pI2Cx->CR1 &= ~(1 << I2C_CR1_PE);

	// Disable start generation
//	pI2Cx->CR1 &= ~(1 << I2C_CR1_START);
}

void i2c_transmit_interrupt(I2C_RegDef_t *pI2Cx, uint8_t *data, uint8_t len, uint8_t addr){

}
