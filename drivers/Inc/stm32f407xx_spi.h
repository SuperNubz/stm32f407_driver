/*
 * stm32f407xx_spi.h
 *
 *  Created on: Apr 13, 2026
 *      Author: preus
 */

#include <stdint.h>
#include "stm32f407xx.h"

#ifndef STM32F407XX_SPI_H_
#define STM32F407XX_SPI_H_


/*
 * Configuration structure for SPIx peripheral
 */
typedef struct{
	uint8_t SPI_DeviceMode;
	uint8_t	SPI_BusConfig;
	uint8_t SPI_SclkSpeed;
	uint8_t SPI_DFF;
	uint8_t SPI_CPOL;
	uint8_t SPI_CPHA;
	uint8_t SPI_SSM;


} SPI_Config_t;


/*
 * Handle Structure for SPIx peripheral
 */
typedef struct {
	SPI_RegDef_t *pSPIx;
	SPI_Config_t SPIConfig;
} SPI_Handle_t;


#endif /* STM32F407XX_SPI_H_ */
