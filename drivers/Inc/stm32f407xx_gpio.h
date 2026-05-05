#include <stdint.h>
#include "stm32f407xx.h"

#ifndef STM32F407XX_GPIO_H
#define STM32F407XX_GPIO_H

/*
 * @GPIO_PIN_NUMBERS
 * GPIO pin numbers
 */
#define GPIO_PIN_NO_0  				0
#define GPIO_PIN_NO_1  				1
#define GPIO_PIN_NO_2  				2
#define GPIO_PIN_NO_3  				3
#define GPIO_PIN_NO_4  				4
#define GPIO_PIN_NO_5  				5
#define GPIO_PIN_NO_6  				6
#define GPIO_PIN_NO_7  				7
#define GPIO_PIN_NO_8  				8
#define GPIO_PIN_NO_9  				9
#define GPIO_PIN_NO_10  			10
#define GPIO_PIN_NO_11 				11
#define GPIO_PIN_NO_12  			12
#define GPIO_PIN_NO_13 				13
#define GPIO_PIN_NO_14 				14
#define GPIO_PIN_NO_15 				15

/*
* This is a Configuration structure for a GPIO pin
*/
typedef struct
{
    uint8_t GPIO_PinNumber;
    uint8_t GPIO_PinMode;
    uint8_t GPIO_PinSpeed;
    uint8_t GPIO_PinPuPdControl;
    uint8_t GPIO_PinOPType;
    uint8_t GPIO_PinAltFuncMode;

} GPIO_PinConfig_t;

/*
* Handle structure for a GPIO Pin
*/
typedef struct 
{
    GPIO_RegDef_t *pGPIOx;               
    GPIO_PinConfig_t GPIO_PinConfig;

} GPIO_Handle_t;

/*
* GPIO Pin Modes
*/
typedef enum {
    GPIO_MODE_INPUT = 0,
    GPIO_MODE_OUTPUT = 1,
    GPIO_MODE_ALTFN = 2,
    GPIO_MODE_ANALOG = 3,
	GPIO_MODE_IT_FT = 4,
	GPIO_MODE_IT_RT = 5,
	GPIO_MODE_IT_RFT = 6,

} GPIO_PinMode_t;

/*
* GPIO Output Type
* for GPIO_PinOPType
*/
typedef enum{
    GPIO_OPTYPE_PUSHPULL = 0,
    GPIO_OPTYPE_OPENDRAIN = 1,

}GPIO_OutputType_t;

/*
* GPIO Output Speed
* for GPIO_PinSpeed
*/
typedef enum{
    GPIO_OPSPEED_LOW = 0,
    GPIO_OPSPEED_MEDIUM = 1,
    GPIO_OPSPEED_HIGH = 2,
    GPIO_OPSPEED_VERYHIGH = 3,

}GPIO_OutputSpeed_t;

/*
* GPIO pin pull up and pull down configuration
* for GPIO_PinPuPdControl
*/
typedef enum{
	GPIO_NO_PUPD = 0,
	GPIO_PIN_PU = 1,
	GPIO_PIN_PD = 2,

}GPIO_PuPdCtrl_t;

/***********************************************
* APIs supported by this driver
* For more information about the APIs check the function definitions
***************************************************/

/*
* Peripheral Clock Setup
*/
void GPIO_PeriClkCtrl(GPIO_RegDef_t *pGPIOx, uint8_t En);

/*
* Init and De-init
*/
void GPIO_Init(GPIO_Handle_t *pGPIOHandle);
void GPIO_DeInit(GPIO_RegDef_t *pGPIOx);

/*
* Data read and write
*/
uint8_t GPIO_ReadFromInputPin(GPIO_RegDef_t *pGPIOx, uint8_t PinNumber);
uint16_t GPIO_ReadFromInputPort(GPIO_RegDef_t *pGPIOx);
void GPIO_WriteToOutputPin(GPIO_RegDef_t *pGPIOx, uint8_t PinNumber, uint8_t Value);
void GPIO_WriteToOutputPort(GPIO_RegDef_t *pGPIOx, uint16_t Vauel);
void GPIO_ToggleOutputPin(GPIO_RegDef_t *pGPIOx, uint8_t PinNumber);

/*
* IRQ Configuration and ISR handling
*/
void GPIO_IRQInterruptConfig(uint8_t IRQNumber, uint8_t En);
void GPIO_IRQInterruptHandling(uint8_t PinNumber, uint8_t IRQPriority);
void GPIO_IRQHandling(uint8_t PinNumber);

void SysTick_Init(void);
void delay_ms(uint32_t millis);

void SysTick_NonBlocking_Init(void);

#endif
