/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32g0xx_it.c
  * @brief   Interrupt Service Routines for Lab 4:
  *          - SysTick_Handler
  *          - TIM3_IRQHandler (synchronous BLANK/XLAT every 4096 GSCLK pulses)
  *          - TIM6_DAC_LPTIM1_IRQHandler (100 ms INA219 acquisition trigger)
  *          - USART2_IRQHandler (UART RX interrupt for terminal commands)
  ******************************************************************************
  */
/* USER CODE END Header */

#include "stm32g0xx_hal.h"
#include "stm32g0xx_it.h"

extern TIM_HandleTypeDef  htim3;
extern TIM_HandleTypeDef  htim6;
extern UART_HandleTypeDef huart2;

void NMI_Handler(void) { while (1) {} }
void HardFault_Handler(void) { while (1) {} }
void SVC_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void TIM3_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim3);
}

void TIM6_DAC_LPTIM1_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim6);
}

void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}
