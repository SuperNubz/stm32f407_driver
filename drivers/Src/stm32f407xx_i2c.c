/*
 * stm32f407xx_i2c.c
 *
 *  Created on: May 22, 2026
 *      Author: preus
 */
#include "stm32f407xx_i2c.h"
#include "stm32f407xx_gpio.h"

#define I2C1_EV 	31
#define I2C1_ER 	32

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

//static void bit_en(I2C_RegDef_t *pI2C, uint8_t pos, uint8_t en){
//	if (en == ENABLE){
//		pI2C->CR1 |= (1 << pos);
//	}
//}


//void i2c_init(I2C_Handle_t *pI2CHandle){
//	uint32_t tempCR1 = 0;
//	uint32_t tempCR2 = 0;
//	uint32_t tempCCR = 0;
//	uint32_t tempTRISE = 0;
//
//	i2c_periph_clk_en(pI2CHandle->pI2Cx, ENABLE);
//
//	if(pI2CHandle->I2CConfig.Mode == I2C_MODE_MASTER){
//		// Set the Peripheral Input Clk
//		tempCR2 |= (pI2CHandle->I2CConfig.ClkFreq << I2C_CR2_FREQ );
//		// Select Mode (Sm/Fm)
//		tempCCR &= ~(1 << I2C_CCR_FS);
//		tempCCR &= ~(1 << I2C_CCR_CCR);
//		if(pI2CHandle->I2CConfig.MasterMode == I2C_MASTERMODE_STANDARD){
//			tempCCR |= (I2C_MASTERMODE_STANDARD << I2C_CCR_FS);
//			// Populate Clock Control Register (CCR)
//			tempCCR |= (pI2CHandle->I2CConfig.CCR << I2C_CCR_CCR);
//		} else if (pI2CHandle->I2CConfig.MasterMode == I2C_MASTERMODE_FAST){
//			tempCCR |= (I2C_MASTERMODE_FAST << I2C_CCR_FS);
//			 // If duty = 0:
//			// If Duty = 1:
//			tempCCR |= (pI2CHandle->I2CConfig.Duty << I2C_CCR_DUTY);
//
//		}
//		// Configure Rise Time (TRISE)
//		tempTRISE |= (pI2CHandle->I2CConfig.TRISE << I2C_TRISE);
//
//		// Clear PE and Start Condition bits
//		tempCR1 &= ~(1 << I2C_CR1_PE);
//		tempCR1 &= ~(1 << I2C_CR1_START);
//
//		// Enable Peripheral
//		tempCR1 |= (1 << I2C_CR1_PE);
//	}
//
//	// Enable Error Interrupt
//	tempCR2 |= (1 << I2C_CR2_ITERREN);
//
//	pI2CHandle->pI2Cx->CR2 = tempCR2;
//	pI2CHandle->pI2Cx->CCR = tempCCR;
//	pI2CHandle->pI2Cx->TRISE = tempTRISE;
//	pI2CHandle->pI2Cx->CR1 = tempCR1;
//
////	pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_START);
//
//}

void i2c_init(I2C_Handle_t *pI2CHandle){
	uint32_t tempCR1 = 0;
	uint32_t tempCR2 = 0;
	uint32_t tempCCR = 0;
	uint32_t tempTRISE = 0;
	uint32_t CCR = 0;

	i2c_periph_clk_en(pI2CHandle->pI2Cx, ENABLE);

	if(pI2CHandle->I2CConfig.Mode == I2C_MODE_MASTER){
		// Set the Peripheral Input Clk
		tempCR2 |= (pI2CHandle->I2CConfig.ClkFreq << I2C_CR2_FREQ );
		// Select Mode (Sm/Fm)
		tempCCR &= ~(1 << I2C_CCR_FS);
		tempCCR &= ~(1 << I2C_CCR_CCR);

		uint32_t PCLK = pI2CHandle->I2CConfig.ClkFreq * 1000000;
		uint32_t PCLK_ns = 1000000000 / PCLK;
		uint32_t MAX_RISE;

		if(pI2CHandle->I2CConfig.MasterMode == I2C_MASTERMODE_STANDARD){
			tempCCR |= (I2C_MASTERMODE_STANDARD << I2C_CCR_FS);
			MAX_RISE = 1000;

			// CCR Auto Calculation depending on SCL Target Speed
//			uint32_t PCLK = pI2CHandle->I2CConfig.ClkFreq * 1000000;
			uint8_t CCR = PCLK / (2 * pI2CHandle->I2CConfig.Speed);
			tempCCR = (uint8_t)CCR;

			// Populate Clock Control Register (CCR)
			tempCCR |= (pI2CHandle->I2CConfig.CCR << I2C_CCR_CCR);


		} else if (pI2CHandle->I2CConfig.MasterMode == I2C_MASTERMODE_FAST){
			tempCCR |= (I2C_MASTERMODE_FAST << I2C_CCR_FS);
			MAX_RISE = 300;
			 // If duty = 0:
			if(pI2CHandle->I2CConfig.Duty == 0){

			// Thigh/Tlow =  2
//			uint32_t PCLK = pI2CHandle->I2CConfig.ClkFreq * 1000000;
			uint8_t CCR = PCLK / (3 * pI2CHandle->I2CConfig.Speed);
			tempCCR = CCR;

			tempCCR |= (pI2CHandle->pI2Cx->CCR << I2C_CCR_CCR);

			} else if (pI2CHandle->I2CConfig.Duty == 1){ // Thigh/Tlow = 16/9
			uint32_t PCLK = pI2CHandle->I2CConfig.ClkFreq * 1000000;
			uint8_t CCR = PCLK / (25  * pI2CHandle->I2CConfig.Speed);
			tempCCR = CCR;

			tempCCR |= (pI2CHandle->pI2Cx->CCR << I2C_CCR_CCR);


			}
			// If Duty = 1:
			tempCCR |= (pI2CHandle->I2CConfig.Duty << I2C_CCR_DUTY);

		}
		// Configure Rise Time (TRISE)
		uint32_t TRISE = (MAX_RISE / PCLK_ns) + 1;

		tempTRISE |= (pI2CHandle->I2CConfig.TRISE << I2C_TRISE);

		// Clear PE and Start Condition bits
		tempCR1 &= ~(1 << I2C_CR1_PE);
		tempCR1 &= ~(1 << I2C_CR1_START);

		// Enable Peripheral
		tempCR1 |= (1 << I2C_CR1_PE);
	}

	// Enable Error Interrupt
	tempCR2 |= (1 << I2C_CR2_ITERREN);

	pI2CHandle->pI2Cx->CR2 = tempCR2;
	pI2CHandle->pI2Cx->CCR = tempCCR;
	pI2CHandle->pI2Cx->TRISE = tempTRISE;
	pI2CHandle->pI2Cx->CR1 = tempCR1;

//	pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_START);

}

void i2c_deinit(I2C_Handle_t *pI2CHandle){
	i2c_periph_clk_en(pI2CHandle->pI2Cx, DISABLE);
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


I2C_Data_ir I2C_Data;
void i2c_transmit_interrupt(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t *data, uint8_t addr){

	I2C_IRQInterruptConfig(I2C1_EV, ENABLE);
	I2C_IRQInterruptConfig(I2C1_ER, ENABLE);

	I2C_Data.len = len;
	I2C_Data.addr = addr;
	I2C_Data.data = data;
	I2C_Data.transmit = true;
//	I2C_Data.counter = 0;

	// Enable Interrupt
	pI2CHandle->pI2Cx->CR2 |= (1 << I2C_CR2_ITEVTEN);
	pI2CHandle->pI2Cx->CR2 |= (1 << I2C_CR2_ITBUFEN);

	// Enable Error Interrupt
	pI2CHandle->pI2Cx->CR2 |= (1 << I2C_CR2_ITERREN);

	// Generate a Start Condition
	I2C_Data.SB = (pI2CHandle->pI2Cx->CR1 |= (1 << I2C_CR1_START));
	I2C_Data.i2c.pI2Cx = pI2CHandle->pI2Cx;

}

void i2c_receive_polling(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr, uint8_t *var){
	uint32_t dummyread;
	uint8_t counter;
	uint8_t val;
	uint8_t data;
	uint8_t data2;
	uint8_t data3;

	counter = 0;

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
		var[counter] = pI2CHandle->pI2Cx->DR;
//		gen_ack(pI2CHandle->pI2Cx, ENABLE);
		len--;
		counter++;
	}
	// WAIT UNTIL BTF = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_BTF)));

	// SET ACK LOW
	gen_ack(pI2CHandle->pI2Cx, DISABLE);

	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_RXNE)));

	// READ DATA N-2
	var[counter++] = (uint8_t)pI2CHandle->pI2Cx->DR;

	// WAIT UNTIL BTF = 1
	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_BTF)));

	// SET STOP HIGH
	stop_en(pI2CHandle->pI2Cx, ENABLE);

	// READ DATA N-1
	var[counter++] = (uint8_t)pI2CHandle->pI2Cx->DR;

	while(!(pI2CHandle->pI2Cx->SR1 & (1 << I2C_SR1_RXNE)));

	// READ DATA N
	var[counter] = (uint8_t)(pI2CHandle->pI2Cx->DR);

	gen_ack(pI2CHandle->pI2Cx, ENABLE);
}

void i2c_receive_interrupt(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr, uint8_t *var){
	uint8_t dummyread;

	I2C_Data.addr = addr;
	I2C_Data.len = len;
	I2C_Data.transmit = false;
	I2C_Data.data = var;

	// Enable IRQInterruptConfig
	I2C_IRQInterruptConfig(I2C1_EV, ENABLE);

	// Enable Event Interrupt, Error Interrupt, and Buffer Interrupt
	pI2CHandle->pI2Cx->CR2 |= (1 << I2C_CR2_ITEVTEN);
	pI2CHandle->pI2Cx->CR2 |= (1 << I2C_CR2_ITERREN);
	pI2CHandle->pI2Cx->CR2 |= (1 << I2C_CR2_ITBUFEN);

	// Generate Start Bit
	start_en(pI2CHandle->pI2Cx, ENABLE);

	// Write to DR Register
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
//	I2C_IRQInterruptConfig(I2C1_EV)


};

void I2C1_EV_IRQHandler(){
	uint32_t dummy;
	if(I2C_Data.transmit == true){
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
			I2C_Data.counter = 0;
			return;
		}
		else if((I2C_Data.len > 0) && (I2C_Data.i2c.pI2Cx->SR1 & (1 << I2C_SR1_TXE))){
				I2C_Data.i2c.pI2Cx->DR = *(I2C_Data.data);
				I2C_Data.len--;
				I2C_Data.data++;
				return;
		}	else if ( (I2C_Data.len <= 0)){
			I2C_Data.i2c.pI2Cx->CR1 |= (1 << I2C_CR1_STOP);
//			I2C_Data.i2c.pI2Cx->CR1 & ~(1 << I2C_CR1_PE);
		}
	} else {
		if(I2C_Data.i2c.pI2Cx->SR1 & (1 << I2C_SR1_SB)){
			/*
			 * Clear SB = 1 by Readiing SR1 register followed by writing DR register with address
			*/

			// Read SR1 Register
			dummy = I2C_Data.i2c.pI2Cx->SR1;

			// Write DR register with target addr
			I2C_Data.i2c.pI2Cx->DR = (I2C_Data.addr << 1) | 1;

			return;
		}
		else if (I2C_Data.i2c.pI2Cx->SR1 & (1 << I2C_SR1_ADDR)){
			/*
			 *  clear ADDR = 1 by reading SR1 register followed by reading SR2
			 *  */
			gen_ack(I2C_Data.i2c.pI2Cx, ENABLE);
			// For 1 byte reception , ACK disable must be performed before clearing the ADDR flag
			if(I2C_Data.len == 1){
				// Disable ACK
				gen_ack(I2C_Data.i2c.pI2Cx, DISABLE);
			}

			if (I2C_Data.len == 2) {
				gen_ack(I2C_Data.i2c.pI2Cx, DISABLE);
				I2C_Data.i2c.pI2Cx->CR1 |= (1 << I2C_CR1_POS);
			}
			// Read SR1
			dummy = I2C_Data.i2c.pI2Cx->SR1;

			// Read SR2
			dummy = I2C_Data.i2c.pI2Cx->SR2;
			return;
		} else if (I2C_Data.len >= 2){
			if(I2C_Data.i2c.pI2Cx->SR1 & (1 << I2C_SR1_BTF)){
				stop_en(I2C_Data.i2c.pI2Cx, ENABLE);
			}
			I2C_Data.data[I2C_Data.counter] = I2C_Data.i2c.pI2Cx->DR;
			I2C_Data.data[I2C_Data.counter++] = I2C_Data.i2c.pI2Cx->DR;
		} else if ((I2C_Data.i2c.pI2Cx->SR1 & (1 << I2C_SR1_RXNE)) && (I2C_Data.len > 3)){
			I2C_Data.data[I2C_Data.counter] = I2C_Data.i2c.pI2Cx->DR;
			I2C_Data.counter++;
			I2C_Data.len--;
		} else if(I2C_Data.len == 3){
			gen_ack(I2C_Data.i2c.pI2Cx, DISABLE);
			I2C_Data.i2c.pI2Cx->CR2 &= ~(1 << I2C_CR2_ITBUFEN);
			I2C_Data.data[I2C_Data.counter] = I2C_Data.i2c.pI2Cx->DR;
			I2C_Data.counter++;
			I2C_Data.len--;
		}
	}

	return;
}

volatile uint32_t i2c1_er_irq_count = 0;
volatile uint32_t i2c1_er_last_sr1 = 0;
volatile uint8_t need_restart = 0;

void I2C1_ER_IRQHandler(void)
{
    i2c1_er_irq_count++;

    I2C_RegDef_t *i2c = I2C_Data.i2c.pI2Cx;
    i2c1_er_last_sr1 = i2c->SR1;

    if (i2c1_er_last_sr1 & (1U << I2C_SR1_AF)) {
        i2c->SR1 &= ~(1U << I2C_SR1_AF);
        i2c->CR1 |= (1U << I2C_CR1_STOP);
        I2C_Data.counter++;
        I2C_Data.len = 0;

        if(I2C_Data.counter >= 5){
        	need_restart = 1;

        	// Turn off the interrupt to prevent it from firing
        	I2C_IRQInterruptConfig(I2C1_EV, DISABLE);

        	// Disable I2C
        	i2c_disable(I2C_Data.i2c.pI2Cx);

        	// De init I2C
        	i2c_deinit(&I2C_Data.i2c);
        }
    }

    return;
}

void i2c_bus_recovery(I2C_Handle_t *pI2CHandle) {
    GPIO_Handle_t pin;

    // 1. Disable peripheral and cut clock
    i2c_disable(pI2CHandle->pI2Cx);
    i2c_deinit(pI2CHandle);
//    pin.pGPIOx


    // 2. Reconfigure PB6 (SCL) and PB9 (SDA) as GPIO OUTPUT open-drain
    pin.pGPIOx = GPIOB;
    pin.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_OUTPUT;
    pin.GPIO_PinConfig.GPIO_PinOPType = GPIO_OPTYPE_OPENDRAIN;
    pin.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_LOW;
    pin.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_NO_PUPD;
    pin.GPIO_PinConfig.GPIO_PinAltFuncMode = 0;
    pin.GPIO_PinConfig.GPIO_PinNumber = 6;
    GPIO_Init(&pin);
    pin.GPIO_PinConfig.GPIO_PinNumber = 9;
    GPIO_Init(&pin);

    // 3. Release both lines high
    GPIO_WriteToOutputPin(GPIOB, 6, 1);
    GPIO_WriteToOutputPin(GPIOB, 9, 1);

    // 4. Send 9 clock pulses
    for(int i = 0; i < 9; i++){
    	GPIO_WriteToOutputPin(GPIOB, 6, 0);
    	delay_ms(1);
    	GPIO_WriteToOutputPin(GPIOB, 6, 1);
    	delay_ms(1);
    }

    // 5. Generate STOP condition
    GPIO_WriteToOutputPin(GPIOB, 9, 0);
    delay_ms(1);
    GPIO_WriteToOutputPin(GPIOB, 6, 1);
    delay_ms(5);
    GPIO_WriteToOutputPin(GPIOB, 9, 1);
    delay_ms(1);

    // 6. Restore PB6 and PB9 as I2C AF4 open-drain
    pin.GPIO_PinConfig.GPIO_PinMode = GPIO_MODE_ALTFN;
    pin.GPIO_PinConfig.GPIO_PinPuPdControl = GPIO_PIN_PU;
    pin.GPIO_PinConfig.GPIO_PinSpeed = GPIO_OPSPEED_HIGH;
    pin.GPIO_PinConfig.GPIO_PinAltFuncMode = 4;
    pin.GPIO_PinConfig.GPIO_PinNumber = 6;

    // 7. Re-initialize the peripheral
    GPIO_Init(&pin);
    pin.GPIO_PinConfig.GPIO_PinNumber = 9;
    GPIO_Init(&pin);

	i2c_init(pI2CHandle);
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

