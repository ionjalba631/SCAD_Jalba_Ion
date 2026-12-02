/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   GPIO initialization for NUCLEO-G071RB:
  *          - PA5 (LIGHT_ACTUATOR / LD4): Push-Pull Output, initial RESET (OFF)
  *          - PC13 (USER_BTN / B1): Input, No Pull (active-low on Nucleo board)
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* GPIO Ports Clock Enable */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* Configure initial GPIO pin Output Level: LIGHT_ACTUATOR = OFF (RESET) */
    HAL_GPIO_WritePin(LIGHT_ACTUATOR_GPIO_Port, LIGHT_ACTUATOR_Pin, GPIO_PIN_RESET);

    /* Configure GPIO pin : USER_BTN_Pin (PC13) */
    GPIO_InitStruct.Pin  = USER_BTN_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(USER_BTN_GPIO_Port, &GPIO_InitStruct);

    /* Configure GPIO pin : LIGHT_ACTUATOR_Pin (PA5) */
    GPIO_InitStruct.Pin   = LIGHT_ACTUATOR_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LIGHT_ACTUATOR_GPIO_Port, &GPIO_InitStruct);
}
