/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.h
  * @brief   TIM1 (4 MHz GSCLK + TRGO), TIM3 (Slave ITR0 = 4096 pulses -> BLANK),
  *          and TIM6 (100 ms periodic INA219 acquisition) prototypes.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim6;

void MX_TIM1_Init(void);
void MX_TIM3_Init(void);
void MX_TIM6_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
