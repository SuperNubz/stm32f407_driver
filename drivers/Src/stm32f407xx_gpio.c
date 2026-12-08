#ifndef STM32F407XX_GPIO_H_
#define STM32F407XX_GPIO_H_

#include "stm32f407xx_gpio.h"
#include <stdint.h>


/*
 * Peripheral Clock Setup
 */

void GPIO_PeriClkCtrl(GPIO_RegDef_t *pGPIOx, uint8_t En){
    if (En == ENABLE){
        if (pGPIOx  == GPIOA){
            GPIOA_PCLK_EN();
        } else if (pGPIOx == GPIOB){
            GPIOB_PCLK_EN();
        } else if (pGPIOx == GPIOC){
            GPIOC_PCLK_EN();
        } else if (pGPIOx == GPIOD){
            GPIOD_PCLK_EN();
        } else if (pGPIOx == GPIOE){
            GPIOE_PCLK_EN();
        } else if (pGPIOx == GPIOF){
            GPIOF_PCLK_EN();
        } else if (pGPIOx == GPIOG){
            GPIOG_PCLK_EN();
        } else if (pGPIOx == GPIOH){
            GPIOH_PCLK_EN();
        } else if (pGPIOx == GPIOI){
            GPIOI_PCLK_EN();
        } else if (pGPIOx == GPIOJ){
            GPIOJ_PCLK_EN();
        } else if (pGPIOx == GPIOK){
            GPIOK_PCLK_EN();
        }
    } else if (En == DISABLE){
        if (pGPIOx  == GPIOA){
            GPIOA_PCLK_DIS();
        } else if (pGPIOx == GPIOB){
            GPIOB_PCLK_DIS();
        } else if (pGPIOx == GPIOC){
            GPIOC_PCLK_DIS();
        } else if (pGPIOx == GPIOD){
            GPIOD_PCLK_DIS();
        } else if (pGPIOx == GPIOE){
            GPIOE_PCLK_DIS();
        } else if (pGPIOx == GPIOF){
            GPIOF_PCLK_DIS();
        } else if (pGPIOx == GPIOG){
            GPIOG_PCLK_DIS();
        } else if (pGPIOx == GPIOH){
            GPIOH_PCLK_DIS();
        } else if (pGPIOx == GPIOI){
            GPIOI_PCLK_DIS();
        } else if (pGPIOx == GPIOJ){
            GPIOJ_PCLK_DIS();
        } else if (pGPIOx == GPIOK){
            GPIOK_PCLK_DIS();
        }
    }
} 

/*
* Init
*/

/*
 * [func]				-	GPIO_Init
 *
 * [desc]				- 	Initializes GPIO Pin
 *
 * param[in]]			-	Handle structure for GPIO
 * param[in]]
 * param[in]]
 *
 * [return]				- 	None
 *
 *
 * [note]				- Refer to the GPIO_Handle_t handle structure in the header file
 *
 */
void GPIO_Init(GPIO_Handle_t *pGPIOHandle){
    uint32_t temp = 0;

    // Enable Clock
    GPIO_PeriClkCtrl(pGPIOHandle->pGPIOx, ENABLE);

    if (pGPIOHandle->GPIO_PinConfig.GPIO_PinMode <= GPIO_MODE_ANALOG){
        // Non-Interrupt Mode
        temp = (pGPIOHandle->GPIO_PinConfig.GPIO_PinMode << (2 * pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber));
        // Clear BitFields for the pin (2 bits per pin)
        pGPIOHandle->pGPIOx->MODER &= ~(0x03 << (2 * pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber));
        // Set BitFields
        pGPIOHandle->pGPIOx->MODER |= temp;
    } else {
        // Interrupt Mode.
    	if(pGPIOHandle->GPIO_PinConfig.GPIO_PinMode == GPIO_MODE_IT_FT){
//    		configure the falling trigger selection register
    		EXTI->FTSR |= (1 << pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber);
//			clear the corresponding RTSR bit
    		EXTI->RTSR &= ~(1 << pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber);

    	} else if (pGPIOHandle->GPIO_PinConfig.GPIO_PinMode == GPIO_MODE_IT_RT){
//    		configure the rising trigger selection register
    		EXTI->RTSR |= (1 << pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber);
//			clear the corresponding FTSR bit
    		EXTI->FTSR &= ~(1 << pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber);
    	} else if (pGPIOHandle->GPIO_PinConfig.GPIO_PinMode == GPIO_MODE_IT_RFT){
//    		configure both the falling and rising trigger selection
    		EXTI->FTSR |= (1 << pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber);
//			clear the corresponding RTSR bit
    		EXTI->RTSR |= (1 << pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber);
    	}

    	//2. configure the GPIO port selection in SYSCFG_EXTICR
    	uint8_t EXTIx = pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber / 4;
    	uint8_t EXTIposx = pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber % 4;
    	uint8_t portcode = GPIO_BASEADDR_TO_CODE(pGPIOHandle->pGPIOx);
    	SYSCFG_PCLK_EN();
    	SYSCFG->EXTICR[EXTIx] |= portcode << (EXTIposx * 4);

    	//3. enable the exti interrupt delivery using IMR
    	EXTI->IMR |= (1 << pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber);
    }

    temp = 0;
    
    //2 Configure Speed Here
    temp = (pGPIOHandle->GPIO_PinConfig.GPIO_PinSpeed << (2 * pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber));
    // Clear then set speed (2 bits per pin)
    pGPIOHandle->pGPIOx->OSPEEDR &= ~(0x03 << (2 * pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber));
    pGPIOHandle->pGPIOx->OSPEEDR |= temp;
    temp = 0;

    //3 Configure pupd settings
    temp = (pGPIOHandle->GPIO_PinConfig.GPIO_PinPuPdControl << (2 * pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber));
    // Clear then set pull-up/pull-down (2 bits per pin)
    pGPIOHandle->pGPIOx->PUPDR &= ~(0x03 << (2 * pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber));
    pGPIOHandle->pGPIOx->PUPDR |= temp;
    temp = 0;

    //4 Configure optype 
    temp = (pGPIOHandle->GPIO_PinConfig.GPIO_PinOPType << (pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber));
    // Clear then set output type (1 bit per pin)
    pGPIOHandle->pGPIOx->OTYPER &= ~(1 << pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber);
    pGPIOHandle->pGPIOx->OTYPER |= temp;
    temp = 0;

    //5 Configure the alt functionality
    if(pGPIOHandle->GPIO_PinConfig.GPIO_PinMode == GPIO_MODE_ALTFN){
        
        uint8_t temp1, temp2;

        temp1 = pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber / 8;
        temp2 = pGPIOHandle->GPIO_PinConfig.GPIO_PinNumber % 8;

        pGPIOHandle->pGPIOx->AF[temp1] &= ~(0xF << ( 4 * temp2 ) ); //clearing
        pGPIOHandle->pGPIOx->AF[temp1] |= (pGPIOHandle->GPIO_PinConfig.GPIO_PinAltFuncMode << (4 * temp2));
    }
}

/*
* De-init
*/
/*
 * [func]				-	GPIO_DeInit
 *
 * [desc]				-	resets the GPIO by resetting the AHB1 Reset register
 *
 * param[in]]			- 	Base address of the GPIO peripheral
 *
 * [return]				-	None
 *
 *
 * [note]
 *
 */
void GPIO_DeInit(GPIO_RegDef_t *pGPIOx){
    if (pGPIOx == GPIOA) GPIOA_REG_RST();
    else if (pGPIOx == GPIOB) GPIOB_REG_RST();
    else if (pGPIOx == GPIOC) GPIOC_REG_RST();
    else if (pGPIOx == GPIOD) GPIOD_REG_RST();
    else if (pGPIOx == GPIOE) GPIOE_REG_RST();
    else if (pGPIOx == GPIOF) GPIOF_REG_RST();
    else if (pGPIOx == GPIOG) GPIOG_REG_RST();
    else if (pGPIOx == GPIOH) GPIOH_REG_RST();
    else if (pGPIOx == GPIOI) GPIOI_REG_RST();
    else if (pGPIOx == GPIOJ) GPIOJ_REG_RST();
    else if (pGPIOx == GPIOK) GPIOK_REG_RST();

}

/*
* Data read
*/

/*
 * [func]				-	GPIO_ReadFromInputPin
 *
 * [desc]				-	Reads data from GPIO Pin
 *
 * param[in]]			- 	Base address of the GPIO peripheral
 * param[in]]			- 	Pin number
 * param[in]]
 *
 * [return]				- 	value from the input pin
 *
 *
 * [note]
 *
 */
uint8_t GPIO_ReadFromInputPin(GPIO_RegDef_t *pGPIOx, uint8_t PinNumber){
	uint8_t value;

	value = (uint8_t)((pGPIOx->IDR >> PinNumber) & 0x1);

	return value;
 }

/*
 * [func]				-	GPIO_ReadFromInputPort
 *
 * [desc]				-	Reads data from GPIO Port
 *
 * param[in]]			- 	Base address of the GPIO peripheral
 * param[in]]
 *
 * [return]				- 	value from the input port
 *
 *
 * [note]
 *
 */
uint16_t GPIO_ReadFromInputPort(GPIO_RegDef_t *pGPIOx){
	uint16_t value;

	value = (uint16_t)(pGPIOx->IDR);

	return value;
}

/*
* Data write
*/

/*
 * [func]				-	GPIO_WriteToOutputPin
 *
 * [desc]				-	Writes data to GPIO Pin if configured as output
 *
 * param[in]]			- 	Base address of the GPIO peripheral
 * param[in]]			- 	Pin number
 * param[in]]			- 	value to be written
 *
 * [return]				- 	none
 *
 *
 * [note]
 *
 */
void GPIO_WriteToOutputPin(GPIO_RegDef_t *pGPIOx, uint8_t PinNumber, uint8_t Value){
	if(Value == 1){
		pGPIOx->ODR |= (1 << PinNumber);
	} else {
		pGPIOx->ODR &= ~(1 << PinNumber);
	}
	pGPIOx ->ODR |= (1 << PinNumber);
}

/*
 * [func]				-	GPIO_WriteToOutputPort
 *
 * [desc]				-	Writes data to GPIO Pin if configured as output
 *
 * param[in]]			- 	Base address of the GPIO peripheral
 * param[in]]			- 	value to be written
 *
 * [return]				- 	none
 *
 *
 * [note]
 *
 */
void GPIO_WriteToOutputPort(GPIO_RegDef_t *pGPIOx, uint16_t Value){
	pGPIOx->ODR = Value;
}

/*
 * [func]				-	GPIO_ToggleOutputPin
 *
 * [desc]				- 	Toggles output pin (On and off)
 *
 * param[in]]			-	Base address of the GPIO Peripheral
 * param[in]]			-	Pin number to toggle
 * param[in]]
 *
 * [return]				-	none
 *
 *
 * [note]
 *
 */
void GPIO_ToggleOutputPin(GPIO_RegDef_t *pGPIOx, uint8_t PinNumber){
	pGPIOx->ODR = pGPIOx->ODR ^ (1 << PinNumber);
}

/*
 * IRQ
 */

/*
 * [func]				-	GPIO_IRQInterruptConfig
 *
 * [desc]				-	Enable or disables interrupt on ARM Cortex M4 Processor
 *
 * param[in]]			-	IRQNumber corresponding to EXTI line
 * param[in]]			-	Enable or Disable (0, 1)
 *
 * [return]					- 	none
 *
 *
 * [note]
 *
 */
void GPIO_IRQInterruptConfig(uint8_t IRQNumber, uint8_t En){
	// Processor Specific
	uint8_t temp = IRQNumber % 32;

	if(En == ENABLE){
		if(IRQNumber <= 31 && IRQNumber >= 0){
			// Program ISER0 Register
			NVIC_ISER->ISER[0] |= (1 << (IRQNumber % 32));
		} else if (IRQNumber > 31 && IRQNumber <= 63){
			// Program ISER1 Register
			NVIC_ISER->ISER[1] |= (1 << temp);
		} else if (IRQNumber > 63 && IRQNumber <= 88){
			NVIC_ISER->ISER[2] |= (1 << temp);
		}
	} else if (En == DISABLE){
		if(IRQNumber <= 31 && IRQNumber >= 0){
					// Program ICER0 Register
			NVIC_ICER->ICER[0] |= (1 << temp);
		} else if (IRQNumber > 31 && IRQNumber <= 63){
					// Program ICER1 Register
			NVIC_ICER->ICER[1] |= (1 << temp);
		} else if (IRQNumber > 63 && IRQNumber <= 88){
			NVIC_ICER->ICER[2] |= (1 << temp);
		}
	}
}

/*
 * [func]					-	GPIO_IRQInterruptHandling
 *
 * [desc]					-	Sets the priority of the Interrupt
 *
 * param[in]]				-	interrupt priority
 * param[in]]				-	IRQ Number corresponding to EXTI line
 * param[in]]
 *
 * [return]					- 	none
 *
 *
 * [note]
 *
 */
void GPIO_IRQInterruptHandling(uint8_t IRQPriority, uint8_t IRQNumber){
	uint8_t irqpos = IRQNumber / 4;
	uint8_t bitpos = IRQNumber % 4;

	uint8_t shift = (bitpos * 8) + 4;

	NVIC_IPR->IPR[irqpos] |= IRQPriority << shift;
}

/*
 * [func]					-	GPIO_IRQHandling
 *
 * [desc]					- 	clears pending flags
 *
 * param[in]]				-	Pin number

 * [return]					- 	none
 *
 *
 * [note]
 *
 */
void GPIO_IRQHandling(uint8_t PinNumber){

	if(EXTI->PR & (1 << PinNumber)){
		// Clear the EXTI PR register
		EXTI->PR |= (1 << PinNumber);
	}

}

void SysTick_Init(void){
	uint32_t clk = 16000000;
	SysTick->RVR = (clk / 1000) - 1;
	SysTick->CVR = 0;
	SysTick->CSR = (1 << 2);
}

/*
 * [func]					-	delay_ms
 *
 * [desc]					- 	Used for blocking delay
 *
 * param[in]]				-	millis - number of milliseconds

 * [return]					- 	none
 *
 *
 * [note]
 *
 */
//void delay_ms(uint32_t millis){
//
//
//	for(uint32_t i = 0; i < millis; i++){
//		uint32_t clk = 16000000;
//		uint32_t reload = (clk / 1000) - 1;
//
//		SysTick->CSR |= (1 << 2);	// Selects the processor clock
//		SysTick->CSR |= (1 << 0);
//
//		SysTick->RVR = reload;
//		SysTick->CVR |= (1 << 0);		// Clears the field to 		while(!(SysTick->CSR & (1 << 16)));
//
//		SysTick->CSR &= ~(1<<0);
//	}
//}
void delay_ms(uint32_t millis)
{
    for(uint32_t i = 0; i < millis; i++)
    {
        SysTick->CVR = 0;
        SysTick->CSR |= (1 << 0);

        while(!(SysTick->CSR & (1 << 16)));

        SysTick->CSR &= ~(1 << 0);
    }
}

/*
 * [func]					-	SysTick_NonBlocking_Init
 *
 * [desc]					- 	Initializes processor clock for non-blocking delays
 *
 * param[in]]				-	none

 * [return]					- 	none
 *
 *
 * [note]
 *
 */
void SysTick_NonBlocking_Init(void){
	 SysTick->RVR = (16000000 / 1000) - 1; // 1 ms
	    SysTick->CVR = 0;

	    SysTick->CSR = (1 << 2) |  // clock source
	                   (1 << 1) |  // interrupt enable
	                   (1 << 0);   // enable
}



#endif
