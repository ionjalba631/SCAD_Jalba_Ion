/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Pin definitions for Lab 5 (PID Light Control: TLC5940 + LDR).
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g0xx_hal.h"

void Error_Handler(void);

/* LDR Analog Input (PA0 / A0 -> ADC1_IN0) */
#define LDR_ADC_Pin           GPIO_PIN_0
#define LDR_ADC_GPIO_Port     GPIOA

/* User Button & ST-LINK UART2 */
#define USER_BTN_Pin          GPIO_PIN_13
#define USER_BTN_GPIO_Port    GPIOC
#define USART2_TX_Pin         GPIO_PIN_2
#define USART2_TX_GPIO_Port   GPIOA
#define USART2_RX_Pin         GPIO_PIN_3
#define USART2_RX_GPIO_Port   GPIOA

/* TLC5940 SPI1 (PA5 SCK, PA7 MOSI) & GSCLK (PA8 TIM1_CH1) */
#define TLC_SCLK_Pin          GPIO_PIN_5
#define TLC_SCLK_GPIO_Port    GPIOA
#define TLC_MOSI_Pin          GPIO_PIN_7
#define TLC_MOSI_GPIO_Port    GPIOA
#define TLC_GSCLK_Pin         GPIO_PIN_8
#define TLC_GSCLK_GPIO_Port   GPIOA

/* TLC5940 Control & Error GPIOs */
#define TLC_XLAT_Pin          GPIO_PIN_0
#define TLC_XLAT_GPIO_Port    GPIOB
#define TLC_BLANK_Pin         GPIO_PIN_1
#define TLC_BLANK_GPIO_Port   GPIOB
#define TLC_XERR_Pin          GPIO_PIN_2
#define TLC_XERR_GPIO_Port    GPIOB
#define TLC_DCPRG_Pin         GPIO_PIN_10
#define TLC_DCPRG_GPIO_Port   GPIOB

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
