/*
 * stm32f407xx_i2c.h
 *
 *  Created on: May 22, 2026
 *      Author: preus
 */
#include "stm32f407xx.h"
#include "stm32f407xx_gpio.h"
#include <stdbool.h>

#ifndef STM32F407XX_I2C_H_
#define STM32F407XX_I2C_H_

typedef struct{
	uint8_t Mode;
	uint8_t ClkFreq;
	uint8_t MasterMode;						// I2C Master Mode Selection
	uint8_t Duty;							// Fm mode duty cycle
	uint8_t CCR;							// Clock Control register in Fm/Sm mode (Master Mode)
	uint8_t TRISE;							// Maximum rise time in Fm/Sm mode (Master Mode)
	uint32_t Speed;
}I2C_Config_t;

typedef struct{
	I2C_RegDef_t *pI2Cx;
	I2C_Config_t I2CConfig;
}I2C_Handle_t;

typedef struct{
	uint8_t addr;
	uint8_t *data;
//	uint8_t *var;
	bool transmit;
	uint32_t len;
	I2C_Handle_t i2c;
	// For  Interrupt
	uint8_t SB;
	uint8_t ADDR;
	uint8_t ADD10;
	uint8_t STOPF;
	uint8_t BTF;
	uint8_t AF;
	uint8_t COUNTER;

	// for error
	uint8_t counter;
} I2C_Data_ir;

/*
 * I2C Mode Options
 */
typedef enum{
	I2C_MODE_MASTER = 1,
	I2C_MODE_SLAVE = 0,
} I2C_Mode_t;

/*
 * I2C Master Mode
 */
typedef enum{
	I2C_MASTERMODE_STANDARD = 0,
	I2C_MASTERMODE_FAST = 1,
} I2C_MasterMode_t;


/*
 * Helper Functions
 */
void i2c_periph_clk_en(I2C_RegDef_t *pI2C, uint8_t En);
static void start_en(I2C_RegDef_t *pI2C, uint8_t En);
static void stop_en(I2C_RegDef_t *pI2C, uint8_t En);
static void gen_ack(I2C_RegDef_t *pI2C, uint8_t En);

void i2c_init(I2C_Handle_t *pI2CHandle);
void i2c_init_basic(I2C_Handle_t *pI2CHandle);
void i2c_deinit(I2C_Handle_t *pI2CHandle);

void i2c_transmit_polling(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t *data, uint8_t addr);
void i2c_transmit_interrupt(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t *data, uint8_t addr);

void i2c_receive_polling(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr, uint8_t *var);
void i2c_receive_interrupt(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr, uint8_t *var);

void i2c_receive_polling_byte(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr);
void i2c_receive_polling_2bytes(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr);
void i2c_receive_polling_nbytes(I2C_Handle_t *pI2CHandle, uint32_t len, uint8_t addr);

void i2c_disable(I2C_RegDef_t *pI2Cx);
void I2C_IRQInterruptConfig(uint8_t IRQNumber, uint8_t en);
void I2C_IRQInterruptHandling(uint8_t IRQNumber);

void i2c_bus_recovery(I2C_Handle_t *pI2CHandle);

#endif /* STM32F407XX_I2C_H_ */
