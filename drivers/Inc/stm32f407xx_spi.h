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


/***********************************************************************************
* OTHER Macros
************************************************************************************/
#define RXBUFF_EMPTY 0
#define RXBUFF_NOT_EMPTY 1
#define TXBUFF_NOT_EMPTY 0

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
 * Handle Structure for SPIx peripheral
 */
typedef struct {
	SPI_RegDef_t *pSPIx;
	SPI_Config_t SPIConfig;
} SPI_Handle_t;

<<<<<<< HEAD
=======
typedef struct{
	volatile uint8_t *data;
	volatile uint8_t len;
	SPI_Handle_t SPI;
} SPI_Interrupt_Handle_t;

typedef enum{
	DRV_OK = 0,
	DRV_ERROR = -1,
	DRV_INVALID_PARAM = -2,
} drv_status_t;



>>>>>>> dbc4c6d747755605da6eebb15a48449f43a6de53
typedef enum {
	SPI_DEVMODE_MASTER = 1,
	SPI_DEVMODE_SLAVE = 0,
} SPI_DeviceMode_t;

typedef enum {
	SPI_FULL_DUPLEX = 0,
	SPI_HALF_DUPLEX = 1,
	SPI_SIMPLEX_TX = 2,
	SPI_SIMPLEX_RX = 3,
} SPI_BusConfig_t;

typedef enum {
	SPI_CLK_DIV2 = 0,
	SPI_CLK_DIV4 = 1,
	SPI_CLK_DIV8 = 2,
	SPI_CLK_DIV16 = 3,
	SPI_CLK_DIV32 = 4,
	SPI_CLK_DIV64 = 5,
	SPI_CLK_DIV128 = 6,
	SPI_CLK_DIV256 = 7,
} SPI_SclkSpeed_t;

typedef enum {
	SPI_DFF_8BITS = 0,
	SPI_DFF_16BITS = 1,
} SPI_DFF_t;

typedef enum {
	SPI_SSM_DIS = 0,
	SPI_SSM_EN = 1,
} SPI_SSM_t;

typedef enum {
	CPOL_LOW = 0,
	CPOL_HIGH = 1,
} SPI_CPOL_t;

typedef enum {
	CPHA_FIRSTCLK = 0,
	CPHA_SECONDCLK = 1,
} SPI_CPHA_t;


typedef struct{
	uint8_t *pRxBuffer;
	uint32_t len;
} SPI_params;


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

uint8_t SPI_Init(SPI_Handle_t *pSPIHandle);
void SPI_DeInit(SPI_RegDef_t *pSPIx);

/*
 * Data send and Receive
 */
void SPI_TransmitData_Polling(SPI_RegDef_t *pSPIx, uint8_t *pTxBuffer, uint32_t len);
uint8_t SPI_ReceiveData(SPI_RegDef_t *pSPIx, uint8_t *pRxBuffer, uint32_t len);
uint8_t SPI_TransmitData_Interrupt(SPI_RegDef_t *pSPIx, uint8_t *pRxBuffer, uint32_t len);


/*
 * IRQ Configuration and ISR handling
 */
void SPI_IRQInterruptConfig(uint8_t IRQNumber, uint8_t En);
void SPI_IRQInterruptHandling(uint8_t PinNumber, uint8_t IRQPriority);
void SPI_IRQHandling(SPI_Handle_t *pHandle);


/*
 * Other Peripheral Controls API
 */
void SPI_PeriphCtrl(SPI_RegDef_t *pSPIx, uint8_t En);
void SPI_SSIConfig(SPI_RegDef_t *pSPIx, uint8_t En);
void SPI_SSOEConfig(SPI_RegDef_t *pSPIx, uint8_t En);
uint8_t SPI_BSYCheck(SPI_RegDef_t *pSPIx);

#endif /* STM32F407XX_SPI_H_ */
