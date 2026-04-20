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

typedef enum{
	DRV_OK = 0,
	DRV_ERROR = -1,
	DRV_INVALID_PARAM = -2,
} drv_status_t;

/*
 * Configuration structure for SPIx peripheral
 */
typedef struct{
	uint8_t SPI_DeviceMode;							// Device is Master or Slave
	uint8_t	SPI_BusConfig;							// Full Duplex, Half Duplex or Simplex(Transmit or Receive only)
	uint8_t SPI_SclkSpeed;							// fpCLK/2, /4, /8, /16, /32, /64, /128/ 256
	uint8_t SPI_DFF;								// 8-bit data format or 16-bit data format
	uint8_t SPI_CPOL;								// Clock polarity	(high or Low)
	uint8_t SPI_CPHA;								// Clock phase		(first frame or second frame)
	uint8_t SPI_SSM;								// Slave Select management


} SPI_Config_t;


/*
 * @SPI_DeviceMode Macros
 */
#define SPI_DEVMODE_MASTER     					1
#define SPI_DEVMODE_SLAVE      					0

/*
 * @SPI_BusConfig Macros
 */
#define SPI_FULL_DUPLEX     					1
#define SPI_HALF_DUPLEX     					2
#define SPI_SIMPLEX_TX    						3
#define SPI_SIMPLEX_RX    						4

/*
 * @SPI_SclkSpeed Macros
 */
#define SPI_CLK_DIV2     						0
#define SPI_CLK_DIV4     						1
#define SPI_CLK_DIV8     						2
#define SPI_CLK_DIV16    						3
#define SPI_CLK_DIV32     						4
#define SPI_CLK_DIV64     						5
#define SPI_CLK_DIV128     						6
#define SPI_CLK_DIV256     						7

/*
 * @SPI_DFF Macros
 */
#define SPI_DFF_8BITS    						0
#define SPI_DFF_16BITS      					1

/*
 * @SPI_SSM Macros
 */
#define SPI_SSM_DIS    							0
#define SPI_SSM_EN      						1



/*
 * @SPI_CPOL Macros
 */
#define CPOL_HIGH     							1
#define CPOL_LOW      							0

/*
 * @SPI_CPHA Macros
 */
#define CPHA_FIRSTCLK     						0
#define CPHA_SECONDCLK      					1


/*
 * Handle Structure for SPIx peripheral
 */
typedef struct {
	SPI_RegDef_t *pSPIx;
	SPI_Config_t SPIConfig;
} SPI_Handle_t;


/************************************************************************
 * 																		*
 * 									APIs								*
 * 																		*
 ************************************************************************/

/*
 * Peripheral Clock Setup
 */
void SPI_PeriClkCtrl(SPI_RegDef_t *pSPIx, uint8_t En);


/*
 * Init and de-init
 */

void SPI_Init(SPI_Handle_t *pSPIHandle);
void SPI_DeInit(SPI_RegDef_t *pSPIx);

/*
 * Data send and Receive
 */
void SPI_TransmitData(SPI_RegDef_t *pSPIx, uint8_t *pTxBuffer, uint32_t len);
uint8_t SPI_ReceiveData(SPI_RegDef_t *pSPIx, uint8_t *pRxBuffer, uint32_t len);


/*
 * IRQ Configuration and ISR handling
 */
void SPI_IRQInterruptConfig(uint8_t IRQNumber, uint8_t En);
void SPI_IRQInterruptHandling(uint8_t PinNumber, uint8_t IRQPriority);
void SPI_IRQHandling(SPI_Handle_t *pHandle);


/*
 * Other Peripheral Controls API
 */



#endif /* STM32F407XX_SPI_H_ */
