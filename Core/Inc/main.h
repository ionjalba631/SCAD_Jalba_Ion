/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   Contains the common defines of the application (NUCLEO-G071RB).
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g0xx_hal.h"

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* Private defines -----------------------------------------------------------*/
#define LDR_ADC_Pin              GPIO_PIN_0  /* A0 (Arduino CN8) -> ADC1_IN0 */
#define LDR_ADC_GPIO_Port        GPIOA

#define USER_BTN_Pin             GPIO_PIN_13
#define USER_BTN_GPIO_Port       GPIOC

#define USART2_TX_Pin            GPIO_PIN_2
#define USART2_TX_GPIO_Port      GPIOA

#define USART2_RX_Pin            GPIO_PIN_3
#define USART2_RX_GPIO_Port      GPIOA

#define LIGHT_ACTUATOR_Pin       GPIO_PIN_5  /* D13 (Arduino CN5) & LD4 */
#define LIGHT_ACTUATOR_GPIO_Port GPIOA

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
