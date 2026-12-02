/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.h
  * @brief   TIM1 (4 MHz GSCLK + TRGO), TIM3 (Slave ITR0 = 4096 pulses -> BLANK),
  *          and TIM14 (PID sampling timer Ts = 10 ms, adjustable 10/50/100 ms).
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
extern TIM_HandleTypeDef htim14;

void MX_TIM1_Init(void);
void MX_TIM3_Init(void);
void MX_TIM14_Init(void);
void TIM14_SetPeriodMs(uint32_t period_ms);

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
