/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Pin definitions for Lab 3 (NUCLEO-G071RB + TLC5940).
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
#define USER_BTN_Pin          GPIO_PIN_13   /* B1 on NUCLEO-G071RB */
#define USER_BTN_GPIO_Port    GPIOC

#define USART2_TX_Pin         GPIO_PIN_2    /* ST-LINK VCP TX */
#define USART2_TX_GPIO_Port   GPIOA

#define USART2_RX_Pin         GPIO_PIN_3    /* ST-LINK VCP RX */
#define USART2_RX_GPIO_Port   GPIOA

/* TLC5940 SPI1 pins (Transmit Only Master) */
#define TLC_SCLK_Pin          GPIO_PIN_5    /* D13 -> SCLK_EXT (SPI1_SCK)  */
#define TLC_SCLK_GPIO_Port    GPIOA

#define TLC_MOSI_Pin          GPIO_PIN_7    /* D11 -> MOSI_EXT (SPI1_MOSI) */
#define TLC_MOSI_GPIO_Port    GPIOA

/* TLC5940 GSCLK PWM pin (TIM1_CH1, 2 MHz, 50% duty) */
#define TLC_GSCLK_Pin         GPIO_PIN_8    /* D7  -> GSCLK_EXT (TIM1_CH1) */
#define TLC_GSCLK_GPIO_Port   GPIOA

/* TLC5940 GPIO control & error pins */
#define TLC_XLAT_Pin          GPIO_PIN_0    /* D10 -> XLAT_EXT  (Output, initial LOW)  */
#define TLC_XLAT_GPIO_Port    GPIOB

#define TLC_BLANK_Pin         GPIO_PIN_1    /* CN10_24 -> BLANK_EXT (Output, initial HIGH) */
#define TLC_BLANK_GPIO_Port   GPIOB

#define TLC_XERR_Pin          GPIO_PIN_2    /* CN10_22 -> XERR (Input Pull-Up, active LOW) */
#define TLC_XERR_GPIO_Port    GPIOB

#define TLC_DCPRG_Pin         GPIO_PIN_10   /* D6  -> DCPRG_EXT (Output, fixed LOW)    */
#define TLC_DCPRG_GPIO_Port   GPIOB

/* I2C1 pins for INA219 (address 0x40, PB8 = SCL, PB9 = SDA) */
#define INA_I2C_SCL_Pin       GPIO_PIN_8    /* D15 -> INA219 SCL (AF6) */
#define INA_I2C_SCL_GPIO_Port GPIOB

#define INA_I2C_SDA_Pin       GPIO_PIN_9    /* D14 -> INA219 SDA (AF6) */
#define INA_I2C_SDA_GPIO_Port GPIOB

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
