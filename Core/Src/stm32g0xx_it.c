/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    stm32g0xx_it.c
 * @brief   Interrupt Service Routines for Lab 5 (PID Light Control).
 ******************************************************************************
 */
/* USER CODE END Header */

#include "stm32g0xx_it.h"
#include "stm32g0xx_hal.h"

extern DMA_HandleTypeDef hdma_adc1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim14;
extern UART_HandleTypeDef huart2;

void NMI_Handler(void) {
  while (1) {
  }
}
void HardFault_Handler(void) {
  while (1) {
  }
}
void SVC_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void) { HAL_IncTick(); }

void DMA1_Channel1_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_adc1); }

void TIM3_IRQHandler(void) { HAL_TIM_IRQHandler(&htim3); }

void TIM14_IRQHandler(void) { HAL_TIM_IRQHandler(&htim14); }

void USART2_IRQHandler(void) { HAL_UART_IRQHandler(&huart2); }
