/*
 * stm32f407xx.h
 *
 *  Created on: Dec 2, 2025
 *      Author: preus
 */
#include <stdint.h>

#ifndef STM32F407XX_H_
#define STM32F407XX_H_

#define ENABLE                  1
#define DISABLE                 0

#define BIT(n) (1 << (n))

/* I2C CONSTANTS
 *
 */
#define SM_MAX_RISE_TIME 1000
#define FM_MAX_RISE_TIME 300

#define FLASH_BASEADDR			0x08000000U
#define SRAM1_BASEADDR			0x20000000U
#define SRAM2_BASEADDR			0x2001C000U
#define	ROM_BASEADDR			0x1FFF0000U
#define SRAM					SRAM1_BASEADDR

#define APB1_BASEADDR			0x40000000U
#define APB2_BASEADDR			0x40010000U
#define AHB1_BASEADDR			0x40020000U
#define AHB2_BASEADDR			0x50000000U

/*
 * SysTick - Processor Specific
 */
#define SYSTICK_BASEADDR		0xE000E010U

/*
 * NVIC - Processor Specific
 */
#define NVIC_ISER_BASEADDR		0xE000E100U								// Base address of Interrupt set-enable Register
#define NVIC_ICER_BASEADDR		0XE000E180U								// Base address of Interrupt Clear-enable Register
#define NVIC_IPR_BASEADDR		0xE000E400U								// Base address of Interrupt Priority Register


/*
 * Systick Register Struct
 */
typedef struct {
	volatile uint32_t CSR;
	volatile uint32_t RVR;
	volatile uint32_t CVR;
	volatile uint32_t CALIB;
} SYSTICK_RegDef_t;



/*
 * NVIC Interrupt Set-enable Register Struct
 */
typedef struct{
	volatile uint32_t ISER[8];

} NVIC_ISER_RegDef_t;

/*
 * NVIC Interrupt Clear-enable Register Struct
 */
typedef struct{
	volatile uint32_t ICER[8];

} NVIC_ICER_RegDef_t;


/*
 * NVIC Interrupt Priority Register Struct
 */
typedef struct{
	volatile uint32_t IPR[59];
} NVIC_IPR_RegDef_t;

#define NVIC_ISER ((NVIC_ISER_RegDef_t*) NVIC_ISER_BASEADDR)				// Interrupt Set-enable Registers
#define NVIC_ICER ((NVIC_ICER_RegDef_t*) NVIC_ICER_BASEADDR)				// Interrupt Clear-enable Registers
#define NVIC_IPR ((NVIC_IPR_RegDef_t*) NVIC_IPR_BASEADDR)					// Interrupt Priority Register

#define SysTick ((SYSTICK_RegDef_t*) SYSTICK_BASEADDR)

/*
 * Base addresses of peripherals which are hanging on APB1 bus
*/
#define TIM2_BASEADDR					(APB1_BASEADDR + 0x0000U)
#define TIM3_BASEADDR					(APB1_BASEADDR + 0x0400U)
#define TIM4_BASEADDR					(APB1_BASEADDR + 0x0800U)
#define TIM5_BASEADDR					(APB1_BASEADDR + 0x0C00U)
#define TIM6_BASEADDR					(APB1_BASEADDR + 0x1000U)
#define TIM7_BASEADDR					(APB1_BASEADDR + 0x1400U)
#define TIM12_BASEADDR					(APB1_BASEADDR + 0x1800U)
#define TIM13_BASEADDR					(APB1_BASEADDR + 0x1C00U)
#define TIM14_BASEADDR					(APB1_BASEADDR + 0x2000U)
#define RTK_BKP_BASEADDR				(APB1_BASEADDR + 0x2800U)
#define WWDG_BASEADDR					(APB1_BASEADDR + 0x2C00U)
#define IWDG_BASEADDR					(APB1_BASEADDR + 0x3000U)
#define I2S2EXT_BASEADDR				(APB1_BASEADDR + 0x3400U)
#define SPI2_I2S2_BASEADDR				(APB1_BASEADDR + 0x3800U)
#define SPI3_I2S3_BASEADDR				(APB1_BASEADDR + 0x3C00U)
#define I2S3EXT_BASEADDR				(APB1_BASEADDR + 0x4000U)
#define USART2_BASEADDR					(APB1_BASEADDR + 0x4400U)
#define USART3_BASEADDR					(APB1_BASEADDR + 0x4800U)
#define UART4_BASEADDR					(APB1_BASEADDR + 0x4C00U)
#define UART5_BASEADDR					(APB1_BASEADDR + 0x5000U)
#define I2C1_BASEADDR					(APB1_BASEADDR + 0x5400U)
#define I2C2_BASEADDR					(APB1_BASEADDR + 0x5800U)
#define I2C3_BASEADDR					(APB1_BASEADDR + 0x5C00U)
#define CAN1_BASEADDR					(APB1_BASEADDR + 0x6400U)
#define CAN2_BASEADDR					(APB1_BASEADDR + 0x6800U)
#define PWR_BASEADDR					(APB1_BASEADDR + 0x7000U)
#define DAC_BASEADDR					(APB1_BASEADDR + 0x7400U)
#define UART7_BASEADDR					(APB1_BASEADDR + 0x7800U)
#define UART8_BASEADDR					(APB1_BASEADDR + 0x7C00U)

/*
 * Base addresses of peripherals which are hanging on APB2 bus
*/
#define TIM1_BASEADDR					(APB2_BASEADDR + 0x0000U)
#define TIM8_BASEADDR					(APB2_BASEADDR + 0x0400U)
#define USART1_BASEADDR					(APB2_BASEADDR + 0x1000U)
#define USART6_BASEADDR					(APB2_BASEADDR + 0x1400U)
#define ADC1_ADC2_ADC3_BASEADDR			(APB2_BASEADDR + 0x2000U)
#define SDIO_BASEADDR					(APB2_BASEADDR + 0x2C00U)
#define SPI1_BASEADDR					(APB2_BASEADDR + 0x3000U)
#define SPI4_BASEADDR					(APB2_BASEADDR + 0x3400U)
#define SYSCFG_BASEADDR					(APB2_BASEADDR + 0x3800U)
#define EXTI_BASEADDR					(APB2_BASEADDR + 0x3C00U)
#define TIM9_BASEADDR					(APB2_BASEADDR + 0x4000U)
#define TIM10_BASEADDR					(APB2_BASEADDR + 0x4400U)
#define TIM11_BASEADDR					(APB2_BASEADDR + 0x4800U)
#define SPI5_BASEADDR					(APB2_BASEADDR + 0x5000U)
#define SPI6_BASEADDR					(APB2_BASEADDR + 0x5400U)
#define SAI1_BASEADDR					(APB2_BASEADDR + 0x5800U)
#define LCD_TFT_BASEADDR				(APB2_BASEADDR + 0x6800U)

/*
 * Base addresses of peripherals which are hanging on AHB1 bus
*/
#define GPIOA_BASEADDR					(AHB1_BASEADDR + 0x0000U)
#define GPIOB_BASEADDR					(AHB1_BASEADDR + 0x0400U)
#define GPIOC_BASEADDR					(AHB1_BASEADDR + 0x0800U)
#define GPIOD_BASEADDR					(AHB1_BASEADDR + 0x0C00U)
#define GPIOE_BASEADDR					(AHB1_BASEADDR + 0x1000U)
#define GPIOF_BASEADDR					(AHB1_BASEADDR + 0x1400U)
#define GPIOG_BASEADDR					(AHB1_BASEADDR + 0x1800U)
#define GPIOH_BASEADDR					(AHB1_BASEADDR + 0x1C00U)
#define GPIOI_BASEADDR					(AHB1_BASEADDR + 0x2000U)
#define GPIOJ_BASEADDR					(AHB1_BASEADDR + 0x2400U)
#define GPIOK_BASEADDR					(AHB1_BASEADDR + 0x2800U)
#define CRC_BASEADDR					(AHB1_BASEADDR + 0x3000U)
#define RCC_BASEADDR					0x40023800UL
#define FLASHINTREG_BASEADDR			(AHB1_BASEADDR + 0x3C00U)
#define BKPSRAM_BASEADDR				(AHB1_BASEADDR + 0x4000U)
#define DMA1_BASEADDR					(AHB1_BASEADDR + 0x6000U)
#define DMA2_BASEADDR					(AHB1_BASEADDR + 0x6400U)
#define ETHERNET_MAC_BASEADDR			(AHB1_BASEADDR + 0x8000U)
#define DMA2D_BASEADDR					(AHB1_BASEADDR + 0xB000U)
#define USBOTGHS_BASEADDR				(AHB1_BASEADDR + 0x2800U)

/*
 * Base addresses of peripherals which are hanging on AHB2 bus
*/
#define USBOTGFS						(AHB2_BASEADDR + 0x00000)
#define DCMI							(AHB2_BASEADDR + 0x50000)
#define CRYP							(AHB2_BASEADDR + 0x60000)
#define HASH							(AHB2_BASEADDR + 0x60400)
#define RNG								(AHB2_BASEADDR + 0x60800)

/*
 * IRQ Number assigned to EXTIn
 */
#define IRQ_EXTI0						6
#define IRQ_EXTI1						7
#define IRQ_EXTI2						8
#define IRQ_EXTI3						9
#define IRQ_EXTI4						10
#define IRQ_EXTI9_5						23
#define IRQ_EXTI15_10					40

/*
*   Peripheral Registers Struct Definition for GPIO
*/
typedef struct 
{
	volatile uint32_t MODER;
	volatile uint32_t OTYPER;
	volatile uint32_t OSPEEDR;
	volatile uint32_t PUPDR;
	volatile uint32_t IDR;
	volatile uint32_t ODR;
	volatile uint32_t BSRR;
	volatile uint32_t LCKR;
	volatile uint32_t AF[2];

} GPIO_RegDef_t;


/*
*   Peripheral Register Struct Definition for SPIx
*/
typedef struct{
	volatile uint32_t CR1;
	volatile uint32_t CR2;
	volatile uint32_t SR;
	volatile uint32_t DR;
	volatile uint32_t CRCPR;
	volatile uint32_t RXCRCR;
	volatile uint32_t TXCRCR;
	volatile uint32_t I2SCFGR;
	volatile uint32_t I2SPR;
} SPI_RegDef_t;


/*
*   Peripheral Register Struct Definition for I2Cx
*/
typedef struct{
	volatile uint32_t CR1;
	volatile uint32_t CR2;
	volatile uint32_t OAR1;
	volatile uint32_t OAR2;
	volatile uint32_t DR;
	volatile uint32_t SR1;
	volatile uint32_t SR2;
	volatile uint32_t CCR;
	volatile uint32_t TRISE;
	volatile uint32_t FLTR;
}I2C_RegDef_t;


/*
 * Peripheral Register Struct Definition for USART
 */
typedef struct{
	volatile uint32_t SR;
	volatile uint32_t DR;
	volatile uint32_t BRR;
	volatile uint32_t CR1;
	volatile uint32_t CR2;
	volatile uint32_t CR3;
	volatile uint32_t USART_GPTR;
}USART_RegDef_t;

/*
* Peripheral Register Struct Definition for RCC
*/
typedef struct
{
   volatile uint32_t CR;
   volatile uint32_t PLLCFGR;
   volatile uint32_t CFGR;
   volatile uint32_t CIR;
   volatile uint32_t AHB1RSTR;
   volatile uint32_t AHB2RSTR;
   volatile uint32_t AHB3RSTR;
   uint32_t RESERVED0;
   volatile uint32_t APB1RSTR;
   volatile uint32_t APB2RSTR;
   uint32_t RESERVED1[2];
   volatile uint32_t AHB1ENR;
   volatile uint32_t AHB2ENR;
   volatile uint32_t AHB3ENR;
   uint32_t RESERVED2;
   volatile uint32_t APB1ENR;
   volatile uint32_t APB2ENR;
   uint32_t RESERVED3[2];
   volatile uint32_t AHB1LPENR;
   volatile uint32_t AHB2LPENR;
   volatile uint32_t AHB3LPENR;
   uint32_t RESERVED4;
   volatile uint32_t APB1LPENR;
   volatile uint32_t APB2LPENR;
   uint32_t RESERVED5[2];
   volatile uint32_t BDCR;
   volatile uint32_t CSR;
   volatile uint32_t SSCGR;
   volatile uint32_t PLLI2SCFGR;
   volatile uint32_t PLLSAICFGR;
   volatile uint32_t DCKCFGR;

} RCC_RegDef_t;

/*
* Peripheral Register Struct Definition for EXTI
*/
typedef struct{
	volatile uint32_t IMR;
	volatile uint32_t EMR;
	volatile uint32_t RTSR;
	volatile uint32_t FTSR;
	volatile uint32_t SWIER;
	volatile uint32_t PR;

}EXTI_RegDef_t;

/*
* Peripheral Register Struct Definition for SYSCFG
*/
typedef struct{
	volatile uint32_t MEMRMP;
	volatile uint32_t PMC;
	volatile uint32_t EXTICR[4];
	uint32_t RESERVED1[2];				// Reserved 0x18 - 0x1C (?)
	volatile uint32_t CMPCR;
	uint32_t RESERVED2;					// Reserved 0x2C	(?)

}SYSCFG_RegDef_t;


/*
* GPIO Peripheral Definitioni
*/
#define GPIOA  ((GPIO_RegDef_t*)GPIOA_BASEADDR)
#define GPIOB  ((GPIO_RegDef_t*)GPIOB_BASEADDR)
#define GPIOC  ((GPIO_RegDef_t*)GPIOC_BASEADDR)
#define GPIOD  ((GPIO_RegDef_t*)GPIOD_BASEADDR)
#define GPIOE  ((GPIO_RegDef_t*)GPIOE_BASEADDR)
#define GPIOF  ((GPIO_RegDef_t*)GPIOF_BASEADDR)
#define GPIOG  ((GPIO_RegDef_t*)GPIOG_BASEADDR)
#define GPIOH  ((GPIO_RegDef_t*)GPIOH_BASEADDR)
#define GPIOI  ((GPIO_RegDef_t*)GPIOI_BASEADDR)
#define GPIOJ  ((GPIO_RegDef_t*)GPIOJ_BASEADDR)
#define GPIOK  ((GPIO_RegDef_t*)GPIOK_BASEADDR)

/*
 * returns port code for given GPIOx base address
 */
#define GPIO_BASEADDR_TO_CODE(x)		((x == GPIOA) ? 0: \
										(x == GPIOB) ? 1: \
										(x == GPIOC) ? 2: \
										(x == GPIOD) ? 3: \
										(x == GPIOE) ? 4: \
										(x == GPIOF) ? 5: \
										(x == GPIOG) ? 6: \
										(x == GPIOH) ? 7: 0 )
/*
* RCC Peripheral Definition
*/
#define RCC ((RCC_RegDef_t*)RCC_BASEADDR)

/*
* EXTI Peripheral Definition
*/
#define EXTI ((EXTI_RegDef_t*)EXTI_BASEADDR)

/*
* SYSCFG Peripheral Definition
*/
#define SYSCFG ((SYSCFG_RegDef_t*)SYSCFG_BASEADDR)

/*
 * SPI Peripheral Definition
 */
#define SPI1 ((SPI_RegDef_t*)SPI1_BASEADDR)
#define SPI2 ((SPI_RegDef_t*)SPI2_I2S2_BASEADDR)
#define SPI3 ((SPI_RegDef_t*)SPI3_I2S3_BASEADDR)
#define SPI4 ((SPI_RegDef_t*)SPI4_BASEADDR)
#define SPI5 ((SPI_RegDef_t*)SPI5_BASEADDR)
#define SPI6 ((SPI_RegDef_t*)SPI6_BASEADDR)

/*
 * I2C Peripheral Definition
 */
#define I2C1 ((I2C_RegDef_t*)I2C1_BASEADDR)
#define I2C2 ((I2C_RegDef_t*)I2C2_BASEADDR)
#define I2C3 ((I2C_RegDef_t*)I2C3_BASEADDR)

/*
 * USART Peripheral Definition
 */
#define USART1 ((USART_RegDef_t*)USART1_BASEADDR)
#define USART2 ((USART_RegDef_t*)USART2_BASEADDR)
#define USART3 ((USART_RegDef_t*)USART3_BASEADDR)
#define USART6 ((USART_RegDef_t*)USART6_BASEADDR)
#define UART4  ((USART_RegDef_t*)UART4_BASEADDR)
#define UART5  ((USART_RegDef_t*)UART5_BASEADDR)
//#define UART7  ((USART_RegDef_t*)UART7_BASEADDR)
//#define UART8  ((USART_RegDef_t*)UART8_BASEADDR)

/*
* Macros for ENABLING GPIOx peripheral clock
*/
#define GPIOA_PCLK_EN()   (RCC->AHB1ENR |= (1 << 0))
#define GPIOB_PCLK_EN()   (RCC->AHB1ENR |= (1 << 1))
#define GPIOC_PCLK_EN()   (RCC->AHB1ENR |= (1 << 2))
#define GPIOD_PCLK_EN()   (RCC->AHB1ENR |= (1 << 3))
#define GPIOE_PCLK_EN()   (RCC->AHB1ENR |= (1 << 4))
#define GPIOF_PCLK_EN()   (RCC->AHB1ENR |= (1 << 5))
#define GPIOG_PCLK_EN()   (RCC->AHB1ENR |= (1 << 6))
#define GPIOH_PCLK_EN()   (RCC->AHB1ENR |= (1 << 7))
#define GPIOI_PCLK_EN()   (RCC->AHB1ENR |= (1 << 8))
#define GPIOJ_PCLK_EN()   (RCC->AHB1ENR |= (1 << 9))
#define GPIOK_PCLK_EN()   (RCC->AHB1ENR |= (1 << 10))

/*
* Macros for DISABLING GPIOx peripheral clock
*/
#define GPIOA_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 0))
#define GPIOB_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 1))
#define GPIOC_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 2))
#define GPIOD_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 3))
#define GPIOE_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 4))
#define GPIOF_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 5))
#define GPIOG_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 6))
#define GPIOH_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 7))
#define GPIOI_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 8))
#define GPIOJ_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 9))
#define GPIOK_PCLK_DIS()   (RCC->AHB1ENR &= ~(1 << 10))

/*
* Macros for ENABLING I2Cx peripheral clock
*/
#define I2C1_PCLK_EN()   (RCC->APB1ENR |= (1 << 21))
#define I2C2_PCLK_EN()   (RCC->APB1ENR |= (1 << 22))
#define I2C3_PCLK_EN()   (RCC->APB1ENR |= (1 << 23))

/*
* Macros for DISABLING I2Cx peripheral clock
*/
#define I2C1_PCLK_DIS()   (RCC->APB1ENR &= ~(1 << 21))
#define I2C2_PCLK_DIS()   (RCC->APB1ENR &= ~(1 << 22))
#define I2C3_PCLK_DIS()   (RCC->APB1ENR &= ~(1 << 23))

/*
* Macros for ENABLING SPIx peripheral clock
*/
#define SPI1_PCLK_EN()   (RCC->APB2ENR |= (1 << 12))
#define SPI4_PCLK_EN()   (RCC->APB2ENR |= (1 << 13))
#define SPI5_PCLK_EN()   (RCC->APB2ENR |= (1 << 20))
#define SPI6_PCLK_EN()   (RCC->APB2ENR |= (1 << 21))
#define SPI2_PCLK_EN()   (RCC->APB1ENR |= (1 << 14))
#define SPI3_PCLK_EN()   (RCC->APB1ENR |= (1 << 15))

/*
* Macros for DISABLING SPIx peripheral clock
*/
#define SPI1_PCLK_DIS() (RCC->APB2ENR &= ~(1 << 12))
#define SPI4_PCLK_DIS() (RCC->APB2ENR &= ~(1 << 13))
#define SPI5_PCLK_DIS() (RCC->APB2ENR &= ~(1 << 20))
#define SPI6_PCLK_DIS() (RCC->APB2ENR &= ~(1 << 21))
#define SPI2_PCLK_DIS() (RCC->APB2ENR &= ~(1 << 14))
#define SPI3_PCLK_DIS() (RCC->APB2ENR &= ~(1 << 15))


/*
* Macros for Enabling USARTx peripheral clock
*/
#define USART1_PCLK_EN()   (RCC->APB2ENR |= (1 << 4))
#define USART2_PCLK_EN()   (RCC->APB1ENR |= (1 << 17))
#define USART3_PCLK_EN()   (RCC->APB1ENR |= (1 << 18))
#define USART6_PCLK_EN()   (RCC->APB2ENR |= (1 << 6))
#define UART4_PCLK_EN()	   (RCC->APB1ENR |= (1 << 19))
#define UART5_PCLK_EN()	   (RCC->APB1ENR |= (1 << 20))

/*
* Macros for Disabling USARTx peripheral clock
*/
#define USART1_PCLK_DIS()   (RCC->APB2ENR &= ~(1 << 4))
#define USART2_PCLK_DIS()   (RCC->APB1ENR &= ~(1 << 17))
#define USART3_PCLK_DIS()   (RCC->APB1ENR &= ~(1 << 18))
#define USART6_PCLK_DIS()   (RCC->APB2ENR &= ~(1 << 6))
#define UART4_PCLK_DIS()	(RCC->APB1ENR &= ~(1 << 19))
#define UART5_PCLK_DIS()	(RCC->APB1ENR &= ~(1 << 20))

/*
* Macros for Enabling SYSCFG peripheral clock
*/
#define SYSCFG_PCLK_EN()   (RCC->APB2ENR |= (1 << 14))


/*
* Macros for RESETING GPIO Peripheral clock
*/
#define GPIOA_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 0)); (RCC->AHB1RSTR &= ~(1 << 0));} while(0)
#define GPIOB_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 1)); (RCC->AHB1RSTR &= ~(1 << 1));} while(0)
#define GPIOC_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 2)); (RCC->AHB1RSTR &= ~(1 << 2));} while(0)
#define GPIOD_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 3)); (RCC->AHB1RSTR &= ~(1 << 3));} while(0)
#define GPIOE_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 4)); (RCC->AHB1RSTR &= ~(1 << 4));} while(0)
#define GPIOF_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 5)); (RCC->AHB1RSTR &= ~(1 << 5));} while(0)
#define GPIOG_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 6)); (RCC->AHB1RSTR &= ~(1 << 6));} while(0)
#define GPIOH_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 7)); (RCC->AHB1RSTR &= ~(1 << 7));} while(0)
#define GPIOI_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 8)); (RCC->AHB1RSTR &= ~(1 << 8));} while(0)
#define GPIOJ_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 9)); (RCC->AHB1RSTR &= ~(1 << 9));} while(0)
#define GPIOK_REG_RST()  do{ (RCC->AHB1RSTR |= (1 << 10)); (RCC->AHB1RSTR &= ~(1 << 10));} while(0)


/***********************************************************************************
* BIT POSITION definition FOR SPI Peripheral
************************************************************************************/
// SPI CR1
#define SPI_CR1_CPHA					0
#define SPI_CR1_CPOL					1
#define SPI_CR1_MSTR					2
#define SPI_CR1_BR						3
#define SPI_CR1_SPE						6
#define SPI_CR1_LSBFIRST				7
#define SPI_CR1_SSI						8
#define SPI_CR1_SSM						9
#define SPI_CR1_RXONLY					10
#define SPI_CR1_DFF						11
#define SPI_CR1_CRCNEXT					12
#define SPI_CR1_CRCEN					13
#define SPI_CR1_BIDIOE					14
#define SPI_CR1_BIDIMODE				15

// SPI CR2
#define SPI_CR2_TXEIE					7
#define SPI_CR2_RXEIE					6
#define SPI_CR2_EERIE					5
#define SPI_CR2_FRF						4
#define SPI_CR2_SSOE					2
#define SPI_CR2_TXDMAEN					1
#define SPI_CR2_RXDMAEN					1


// SPI SR
#define SPI_SR_RXNE						0
#define SPI_SR_TXE						1
#define SPI_SR_CHSIDE					2
#define SPI_SR_UDR						3
#define SPI_SR_CRCERR					4
#define SPI_SR_MODF						5
#define SPI_SR_OVR						6
#define SPI_SR_BSY						7
#define SPI_SR_FRE						8


/***********************************************************************************
* BIT POSITION definition FOR I2C Peripheral
************************************************************************************/
/* I2C CLOCK REGISTER 1 (CR1) */
#define I2C_CR1_SWRST				15
#define I2C_CR1_ALERT				13
#define I2C_CR1_PEC					12
#define I2C_CR1_POS					11
#define I2C_CR1_ACK					10
#define I2C_CR1_STOP				9
#define I2C_CR1_START				8
#define I2C_CR1_NOSTRETCH			7
#define I2C_CR1_ENGC				6
#define I2C_CR1_ENPEC				5
#define I2C_CR1_ENARP				4
#define I2C_CR1_SMBTYPE				3
#define I2C_CR1_SMBUS				1
#define I2C_CR1_PE					0

/* I2C CLOCK REGISTER 2 (CR2) */
#define I2C_CR2_LAST				12
#define I2C_CR2_DMAEN				11
#define I2C_CR2_ITBUFEN				10
#define I2C_CR2_ITEVTEN				9
#define I2C_CR2_ITERREN				8
#define I2C_CR2_FREQ				0

/* I2C STARTUS REGISTER 1 (SR1) */
#define I2C_SR1_SMBALERT			15
#define I2C_SR1_TIMOUT				14
#define I2C_SR1_PECERR				12
#define I2C_SR1_OVR					11
#define I2C_SR1_AF					10
#define I2C_SR1_ARLO				9
#define I2C_SR1_BERR				8
#define I2C_SR1_TXE					7
#define I2C_SR1_RXNE				6
#define I2C_SR1_STPF				4
#define I2C_SR1_ADD10				3
#define I2C_SR1_BTF					2
#define I2C_SR1_ADDR				1
#define I2C_SR1_SB					0

/* I2C STARTUS REGISTER 1 (SR2) */
#define I2C_SR2_BUSY				1

/* I2C CLOCK CONTROL REGISTER (CCR) */
#define I2C_CCR_FS					15
#define I2C_CCR_DUTY				14
#define I2C_CCR_CCR					0

/* I2C MAXIMUM RISE TIME REGISTER (TRISE) */
#define I2C_TRISE					0


/***********************************************************************************
* BIT POSITION definition FOR USART Peripheral
************************************************************************************/
/* USART Status Register */
#define USART_SR_CTS				9
#define USART_SR_LBD				8
#define USART_SR_TXE				7
#define USART_SR_TC					6
#define USART_SR_RXNE				5
#define USART_SR_IDLE				4
#define USART_SR_ORE				3
#define USART_SR_NF					2
#define USART_SR_FE					1
#define USART_SR_PE					0

/* USART Data Register */
#define USART_DR					0

/* USART Baud Rate Register */
#define USART_BRR_DIV_MANTISSA		4
#define USART_BRR_DIV_FRACTION		0

/* USART Control Register 1 */
#define USART_CR1_OVER8				15
#define USART_CR1_UE				13
#define USART_CR1_M					12
#define USART_CR1_WAKE				11
#define USART_CR1_PCE				10
#define USART_CR1_PS				9
#define USART_CR1_PEIE				8
#define USART_CR1_TXEIE				7
#define USART_CR1_TCIE				6
#define USART_CR1_RXNEIE			5
#define USART_CR1_IDLEIE			4
#define USART_CR1_TE				3
#define USART_CR1_RE				2
#define USART_CR1_RWU				1
#define USART_CR1_SBK				0

/* USART Control Register 2 */
#define USART_CR2_LINEN				14
#define USART_CR2_STOP				12
#define USART_CR2_CLKEN				11
#define USART_CR2_CPOL				10
#define USART_CR2_CPHA				9
#define USART_CR2_LBCL				8
#define USART_CR2_LBDIE				6
#define USART_CR2_LBDL				5
#define USART_CR2_ADD				0

/* USART Control Register 3 */
#define USART_CR3_ONEBIT			11
#define USART_CR3_CTSIE				10
#define USART_CR3_CTSE				9
#define USART_CR3_RTSE				8
#define USART_CR3_DMAT				7
#define USART_CR3_DMAR				6
#define USART_CR3_SCEN				5
#define USART_CR3_NACK				4
#define USART_CR3_HDSEL				3
#define USART_CR3_IRLP				2
#define USART_CR3_IREN				1
#define USART_CR3_EIE				0

/* USART guard time and prescaler register */
#define USART_GPTR_GT				8
#define USART_GPTR_PSC				0




/***********************************************************************************
* OTHER Macros
************************************************************************************/


#include "stm32f407xx_gpio.h"
#include "stm32f407xx_spi.h"
#include "stm32f407xx_i2c.h"
#include "stm32f407xx_usart.h"


#endif /* STM32F407XX_H_ */
