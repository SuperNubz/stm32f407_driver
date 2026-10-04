/*
 * stm32f407xx_i2c.c
 *
 *  Created on: May 22, 2026
 *      Author: preus
 */
#include "stm32f407xx_i2c.h"

/*
 * Helper Functions
 */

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

static void start_en(I2C_RegDef_t *pI2C, uint8_t En){
	if(En == ENABLE){
		pI2C->CR1 |= (1 << I2C_CR1_START);
	} else {
		pI2C->CR1 &= ~(1 << I2C_CR1_START);
	}
}

static void stop_en(I2C_RegDef_t *pI2C, uint8_t En){
	if (En == ENABLE){
		pI2C->CR1 |= (1 << I2C_CR1_STOP);
	} else {
		pI2C->CR1 &= ~(1 << I2C_CR1_STOP);
	}
}

static void gen_ack(I2C_RegDef_t *pI2C, uint8_t En){
	if (En == ENABLE){
		pI2C->CR1 |= (1 << I2C_CR1_ACK);
	} else {
		pI2C->CR1 &= ~(1 << I2C_CR1_ACK);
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
		tempCR1 &= ~(1 << I2C_CR1_PE);
		tempCR1 &= ~(1 << I2C_CR1_START);

		// Enable Peripheral
		tempCR1 |= (1 << I2C_CR1_PE);
		// Generate start condition
//		tempCR1 |= (1 << I2C_CR1_START);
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

void i2c_transmit_polling(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t *data, uint8_t addr){

	// Wait until Start condition is generated
	uint32_t dummyread;
	len = len + 1;

	// Generate Start Condition
	pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_START);

	// Wait until Start Condition is generated
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_SB))){}

	// Send Addr + Write
	pI2CHandle->pI2Cx->DR = (addr << 1);

	// Wait until ADDR is set
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_ADDR)));

	// Clear SR1 and SR2
	dummyread = pI2CHandle->pI2Cx->SR1;
	dummyread = pI2CHandle->pI2Cx->SR2;

	while(!(pI2CHandle->pI2Cx->SR1  & (1 << I2C_SR1_TXE)));

	while(len > 1){
		pI2CHandle->pI2Cx->DR = *data;
		while(!(pI2CHandle->pI2Cx->SR1  & (1 << I2C_SR1_TXE)));
		len--;
		data++;

	}

	pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_STOP);
}

void i2c_receive_polling(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr){
	uint32_t dummyread;
	uint8_t val;
	uint8_t data;
	uint8_t data2;
	uint8_t data3;


	pI2CHandle->pI2Cx->CR1 &= ~(1 << I2C_CR1_POS);

	// Generate START
	start_en(pI2CHandle->pI2Cx, ENABLE);

	gen_ack(pI2CHandle->pI2Cx, ENABLE);

	// Wait unit SB = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_SB)));

	// Clear SB by reading SR1 then writing DR with target address
	dummyread = pI2CHandle->pI2Cx->SR1;
	pI2CHandle->pI2Cx->DR = (addr << 1) | 1;

//	gen_ack(pI2CHandle->pI2Cx, ENABLE);

	// Wait until ADDR = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_ADDR)));

	// Clear ADDR = 1
	dummyread = pI2CHandle->pI2Cx->SR1;
	dummyread = pI2CHandle->pI2Cx->SR2;

//	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_RXNE)));
	while(len > 3){
		while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_RXNE)));
		val = pI2CHandle->pI2Cx->DR;
//		gen_ack(pI2CHandle->pI2Cx, ENABLE);
		len--;
	}
	// WAIT UNTIL BTF = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_BTF)));

	// SET ACK LOW
	gen_ack(pI2CHandle->pI2Cx, DISABLE);

	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_RXNE)));

	// READ DATA N-2
	data = pI2CHandle->pI2Cx->DR;

	// WAIT UNTIL BTF = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_BTF)));

	// SET STOP HIGH
	stop_en(pI2CHandle->pI2Cx, ENABLE);

	// READ DATA N-1
	data2 = pI2CHandle->pI2Cx->DR;

	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_RXNE)));

	// READ DATA N
	data3 = pI2CHandle->pI2Cx->DR;

	gen_ack(pI2CHandle->pI2Cx, ENABLE);


//	 STOP REQUEST
//	stop_en(pI2CHandle->pI2Cx, ENABLE);
}

void i2c_receive_polling_byte(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr){
	uint32_t dummyread;
	uint32_t data;

	start_en(pI2CHandle->pI2Cx, ENABLE);

	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_SB)));

	// CLEAR SB = 1
	dummyread = pI2CHandle->pI2Cx->SR1;

	// SEND ADDR + READ
	pI2CHandle->pI2Cx->DR = (addr << 1) | 1;

	// WAIT FOR ADDR = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_ADDR)));

	// ACK DISABLE
	gen_ack(pI2CHandle->pI2Cx, DISABLE);

	// CLEAR ADDR = 1
	dummyread = pI2CHandle->pI2Cx->SR1;
	dummyread = pI2CHandle->pI2Cx->SR2;

	// WAIT UNTIL THERE'S DATA IN RX BUFFER
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_RXNE)));

	// READ DATA
	data = pI2CHandle->pI2Cx->DR;

	// STOP REQUEST
	stop_en(pI2CHandle->pI2Cx, ENABLE);

}

void i2c_receive_polling_2bytes(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr){
	uint32_t dummyread;
	uint32_t data;
	uint32_t data2;

	// SEND START BIT
	start_en(pI2CHandle->pI2Cx, ENABLE);

	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_SB)));

	// CLEAR SB = 1
	dummyread = pI2CHandle->pI2Cx->SR1;

	// SEND ADDR + READ
	pI2CHandle->pI2Cx->DR = (addr << 1) | 1;

	// WAIT FOR ADDR = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_ADDR)));

	// ACK DISABLE
	gen_ack(pI2CHandle->pI2Cx, DISABLE);

	// SET POS HIGH
	pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_POS);

	// CLEAR ADDR
	dummyread = pI2CHandle->pI2Cx->SR1;
	dummyread = pI2CHandle->pI2Cx->SR2;

	// WAIT UNTIL BTF = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_BTF)));

	// STOP REQUEST
	stop_en(pI2CHandle->pI2Cx, ENABLE);

	// READ DATA
	data = pI2CHandle->pI2Cx->DR;
	data2 = pI2CHandle->pI2Cx->DR;
}

void i2c_receive_polling_nbytes(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr){
	uint32_t dummyread;
	uint32_t data;
	uint32_t data2;
	uint32_t data3;

	gen_ack(pI2CHandle->pI2Cx, ENABLE);

	// SEND START
	start_en(pI2CHandle->pI2Cx, ENABLE);

	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_SB)));

	// CLEAR SB = 1
	dummyread = pI2CHandle->pI2Cx->SR1;

	// SEND ADDR + READ
	pI2CHandle->pI2Cx->DR = (addr << 1) | 1;

	// WAIT FOR ADDR = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_ADDR)));

//	// ACK DISABLE
//		gen_ack(pI2CHandle->pI2Cx, DISABLE);
//
//		// SET POS HIGH
//		pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_POS);

	// CLEAR ADDR
	dummyread = pI2CHandle->pI2Cx->SR1;
	dummyread = pI2CHandle->pI2Cx->SR2;

	// WAIT UNTIL BTF = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_BTF)));

	// SET ACK LOW
	gen_ack(pI2CHandle->pI2Cx, DISABLE);

	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_RXNE)));

	// READ DATA N-2
	data = pI2CHandle->pI2Cx->DR;

	// WAIT UNTIL BTF = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_BTF)));

	// SET STOP HIGH
	stop_en(pI2CHandle->pI2Cx, ENABLE);

	// READ DATA N-1
	data2 = pI2CHandle->pI2Cx->DR;

	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_RXNE)));

	// READ DATA N
	data3 = pI2CHandle->pI2Cx->DR;

//	i2c_disable(pI2CHandle->pI2Cx);

}

I2C_Data_ir I2C_Data;
void i2c_transmit_interrupt(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t *data, uint8_t addr){

	I2C_IRQInterruptConfig(31, ENABLE);

	I2C_Data.len = len;
	I2C_Data.addr = addr;
	I2C_Data.data = data;

	// Enable Interrupt
	pI2CHandle->pI2Cx->CR2 |= (1 << I2C_CR2_ITEVEN);
	pI2CHandle->pI2Cx->CR2 |= (1 << I2C_CR2_ITBUFEN);

	// Generate a Start Condition
	I2C_Data.SB = (pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_START));
	I2C_Data.i2c.pI2Cx = pI2CHandle->pI2Cx;

}

void i2c_disable(I2C_RegDef_t *pI2Cx){
	pI2Cx->CR1 &= ~(1 << I2C_CR1_PE);
}

void I2C_IRQInterruptConfig(uint8_t IRQNumber, uint8_t en){
	uint8_t number = IRQNumber / 32;
	uint8_t position = IRQNumber % 32;

	if(en == ENABLE){
		NVIC_ISER->ISER[number] |= (1 << position);
	} else if (en == DISABLE){
		NVIC_ISER->ISER[number] &= ~(1 << position);
	}
};
void I2C_IRQInterruptHandling(uint8_t IRQNumber){

};

void I2C1_EV_IRQHandler(){
	uint32_t dummy;
	if(I2C_Data.i2c.pI2Cx->SR1 & (1 << I2C_SR1_SB)){
		dummy = I2C_Data.i2c.pI2Cx->SR1;
		I2C_Data.i2c.pI2Cx->DR = (I2C_Data.addr << 1);
		return;
	}
		else if ((I2C_Data.i2c.pI2Cx->SR1 & (1 << I2C_SR1_ADDR)) && (I2C_Data.i2c.pI2Cx->SR1 & ~(1 << I2C_SR1_TXE))){
		dummy = I2C_Data.i2c.pI2Cx->SR1;
		dummy = I2C_Data.i2c.pI2Cx->SR2;
		I2C_Data.i2c.pI2Cx->DR = *(I2C_Data.data);
		I2C_Data.len--;
		I2C_Data.data++;
		return;
	}
		else if((I2C_Data.len > 0) && (I2C_Data.i2c.pI2Cx->SR1 & (1 << I2C_SR1_TXE))){
			I2C_Data.i2c.pI2Cx->DR = *(I2C_Data.data);
			I2C_Data.len--;
			I2C_Data.data++;
			return;
	}	else if ( (I2C_Data.len <= 0)){
		I2C_Data.i2c.pI2Cx->CR1 |= (1 << I2C_CR1_STOP);
	}

	return;
}

