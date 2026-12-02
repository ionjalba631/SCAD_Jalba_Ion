/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32g0xx_it.c
  * @brief   Interrupt Service Routines (SysTick + TIM3 BLANK/XLAT refresh).
  ******************************************************************************
  */
/* USER CODE END Header */

#include "stm32g0xx_hal.h"
#include "stm32g0xx_it.h"

extern TIM_HandleTypeDef htim3;

void NMI_Handler(void)
{
    while (1)
    {
    }
}

void HardFault_Handler(void)
{
    while (1)
    {
    }
}

void SVC_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void TIM3_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim3);
}
