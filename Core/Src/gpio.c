/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   GPIO initialization for Lab 3 (TLC5940 control + USER button):
  *          - PB0  (XLAT):  Output PP, initial RESET (LOW)
  *          - PB1  (BLANK): Output PP, initial SET   (HIGH -> LEDs OFF at boot)
  *          - PB10 (DCPRG): Output PP, fixed RESET   (LOW -> max EEPROM DC)
  *          - PB2  (XERR):  Input, Pull-Up (open-drain active-LOW fault flag)
  *          - PC13 (B1):    Input, No Pull (active-LOW USER button)
  ******************************************************************************
  */
/* USER CODE END Header */

#include "gpio.h"

void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* GPIO Ports Clock Enable */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Safe initial output levels: BLANK = HIGH (outputs OFF), XLAT = LOW, DCPRG = LOW */
    HAL_GPIO_WritePin(TLC_BLANK_GPIO_Port, TLC_BLANK_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(TLC_XLAT_GPIO_Port,  TLC_XLAT_Pin,  GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TLC_DCPRG_GPIO_Port, TLC_DCPRG_Pin, GPIO_PIN_RESET);

    /* Configure PC13 (USER_BTN) */
    GPIO_InitStruct.Pin  = USER_BTN_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(USER_BTN_GPIO_Port, &GPIO_InitStruct);

    /* Configure PB0 (XLAT), PB1 (BLANK), PB10 (DCPRG) as fast Push-Pull Outputs */
    GPIO_InitStruct.Pin   = TLC_XLAT_Pin | TLC_BLANK_Pin | TLC_DCPRG_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Configure PB2 (XERR) as Input with internal Pull-Up (open-drain active-LOW) */
    GPIO_InitStruct.Pin  = TLC_XERR_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(TLC_XERR_GPIO_Port, &GPIO_InitStruct);
}
