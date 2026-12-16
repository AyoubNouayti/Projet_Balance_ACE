#include "stm32f4xx_hal_tim.h"
#include "stm32f4xx_ll_rcc.h"

#define TIM_CR1_CEN_BIT   (1U << 0)
#define TIM_DIER_UIE_BIT  (1U << 0)

//=======================================================================
void HAL_TIM_IRQHandler(TIM_HandleTypeDef *htim)
{
	htim->Instance->SR &= ~0x1F; // Acquittement de l'interruption
	HAL_TIM_PeriodElapsedCallback(htim); // Appel de la fonction de callback ( définie dans le main.c )
}
//=======================================================================
int HAL_TIM_wait_ms(TIM_HandleTypeDef *htim, uint32_t ms)
{
    return 0;
}
//=======================================================================
int HAL_TIM_wait_us(TIM_HandleTypeDef *htim, uint32_t us)
{
    return 0;
}
//=======================================================================
int HAL_TIM_Base_Init(TIM_HandleTypeDef *htim)
{
	htim->Instance->SR &= ~0x1F; // clear pending interrupts
	htim->Instance->CR1 = (htim->Instance->CR1 & 0xFC00); // set mode
	htim->Instance->PSC = htim->Init.Prescaler; // set prescaler
	htim->Instance->ARR =htim->Init.Period; 	// set period
	
    return 0;
}
//=======================================================================
// AJOUTE (Tache 1) : demarre le compteur, sans interruption
void HAL_TIM_Base_Start(TIM_HandleTypeDef *htim)
{
	htim->Instance->CNT = 0;               // on repart de 0
	htim->Instance->CR1 |= TIM_CR1_CEN_BIT; // CEN = 1 : le compteur tourne
}
//=======================================================================
// AJOUTE (Tache 1) : demarre le compteur ET autorise l'interruption
// "fin de periode" (Update Event) cote timer.
void HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *htim)
{
	htim->Instance->DIER |= TIM_DIER_UIE_BIT; // autorise l'IT sur update event
	htim->Instance->CNT = 0;
	htim->Instance->CR1 |= TIM_CR1_CEN_BIT;   // CEN = 1 : demarrage
}
//=======================================================================
// AJOUTE (Tache 1) : arrete le compteur
void HAL_TIM_Base_Stop(TIM_HandleTypeDef *htim)
{
	htim->Instance->CR1 &= ~TIM_CR1_CEN_BIT;
}
//=======================================================================
// AJOUTE (Tache 1) : arrete le compteur et l'interruption associee
void HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *htim)
{
	htim->Instance->CR1  &= ~TIM_CR1_CEN_BIT;
	htim->Instance->DIER &= ~TIM_DIER_UIE_BIT;
}
//=======================================================================
int HAL_TIM_PWM_Init(TIM_HandleTypeDef *htim )
{
	htim->Instance->SR &= ~0x1F; 	// clear pending interrupts
	htim->Instance->BDTR = 0x8000;  // Main output enable
	htim->Instance->CR1 = (1<<7); 	// set mode
	htim->Instance->PSC = htim->Init.Prescaler;	// set prescaler
	htim->Instance->ARR = htim->Init.Period; 	// set period
	
    return 0;
}
//=======================================================================
int HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t dutycycle, uint32_t oe )
{
	if (channel>4 || dutycycle>100) return 0;
	
	switch(channel)
	{
	case 1 : htim->Instance->CCR1 = (htim->Instance->ARR+1)*dutycycle/100; break;
	case 2 : htim->Instance->CCR2 = (htim->Instance->ARR+1)*dutycycle/100; break;
	case 3 : htim->Instance->CCR3 = (htim->Instance->ARR+1)*dutycycle/100; break;
	case 4 : htim->Instance->CCR4 = (htim->Instance->ARR+1)*dutycycle/100; break;
	default : break;
	}

	channel = channel - 1;
	switch(channel)
	{
	case 0 : htim->Instance->CCMR1 = (htim->Instance->CCMR1 & ~(0xFF << ((channel & 1)<<3))) | (((6<<4) | (1<<3)) << ((channel & 1)<<3)); break;
	case 1 : htim->Instance->CCMR1 = (htim->Instance->CCMR1 & ~(0xFF << ((channel & 1)<<3))) | (((6<<4) | (1<<3)) << ((channel & 1)<<3)); break;
	case 2 : htim->Instance->CCMR2 = (htim->Instance->CCMR2 & ~(0xFF << ((channel & 1)<<3))) | (((6<<4) | (1<<3)) << ((channel & 1)<<3)); break;
	case 3 : htim->Instance->CCMR2 = (htim->Instance->CCMR2 & ~(0xFF << ((channel & 1)<<3))) | (((6<<4) | (1<<3)) << ((channel & 1)<<3)); break;
	default : break;
	}

	if (oe)
	{
		htim->Instance->CCER = (htim->Instance->CCER & ~(0xF<<(channel<<2))) | (1 << (channel<<2));
	}
	else
	{
		htim->Instance->CCER = (htim->Instance->CCER & ~(0xF<<(channel<<2)));
	}
	
	return 0;
}
//=======================================================================
int HAL_TIM_PWM_Channel_Set(TIM_HandleTypeDef *htim,  uint32_t channel, uint32_t dutycycle )
{
	if (channel>4 || dutycycle>100) return 0;
	
	switch(channel)
	{
		case 1 : htim->Instance->CCR1 = (htim->Instance->ARR+1)*dutycycle/100; break;
		case 2 : htim->Instance->CCR2 = (htim->Instance->ARR+1)*dutycycle/100; break;
		case 3 : htim->Instance->CCR3 = (htim->Instance->ARR+1)*dutycycle/100; break;
		case 4 : htim->Instance->CCR4 = (htim->Instance->ARR+1)*dutycycle/100; break;
		default : break;
	}

	return 0;
}
//=======================================================================
