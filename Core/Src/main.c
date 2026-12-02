/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Lab 5 - Closed-Loop PID Light Intensity Regulation
  *                   (LED1 on TLC5940 OUT3 + LDR on ADC1 PA0 with Circular DMA).
  *
  * Peripherals:
  *   - SPI1 (PA5 SCK, PA7 MOSI): 4 MHz Transmit Only Master -> TLC5940 SIN/SCLK
  *   - TIM1_CH1 (PA8):           4 MHz PWM (50%) -> GSCLK + TRGO
  *   - TIM3 (Slave ITR0):        4096 GSCLK pulses (1.024 ms) -> BLANK / XLAT
  *   - ADC1 (PA0) + DMA1_Ch1:    Circular 96-sample buffer (~1.04 ms = 1 PWM period)
  *   - TIM14 (Ts = 10 ms):       PID sampling period (runtime adjustable 10/50/100 ms)
  *   - USART2 (115200, RX IRQ):  Commands: R/KP/KI/KD/MAN/AUTO/AW1/AW0/RST/TS/LIVE/LOG
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "gpio.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "pid_controller.h"
#include "tlc5940.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 96 samples x 10.81 us (160.5+12.5 @ 16 MHz) = 1.038 ms ≈ 1 full TLC5940 PWM period */
#define LDR_DMA_BUF_LEN         96U
#define CMD_BUF_SIZE            48U
#define WHITE_LED_CHANNEL       TLC5940_CH_WHITE  /* OUT3 -> LED1 */
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static Tlc5940_Handle_t  g_tlc;
static Pid_Controller_t  g_pid;

static volatile uint16_t g_adc_dma_buf[LDR_DMA_BUF_LEN];
static volatile uint8_t  g_xlat_pending = 0U;
static volatile uint8_t  g_pid_tick     = 0U;

/* Interrupt-driven UART2 RX buffer */
static uint8_t           g_rx_byte = 0U;
static char              g_rx_buf[CMD_BUF_SIZE];
static volatile uint32_t g_rx_len = 0U;
static char              g_cmd_ready_buf[CMD_BUF_SIZE];
static volatile uint8_t  g_cmd_ready = 0U;

/* Control loop state */
static bool     g_auto_mode    = true;   /* true = AUTO (PID), false = MAN */
static float    g_setpoint_r   = 50.0f;  /* Default setpoint r = 50% */
static float    g_y_pct        = 0.0f;   /* Measured light y = 100*(1 - ADC/4095) */
static uint16_t g_u_cmd        = 0U;     /* Actuator grayscale OUT3 (0..4095) */
static uint32_t g_ts_ms        = 10U;    /* Sampling period Ts in ms */
static uint32_t g_decimation   = 5U;     /* Print 1 line every 5 ticks (50 ms @ Ts=10ms) */
static uint32_t g_dec_counter  = 0U;
static bool     g_tx_enabled   = true;
static bool     g_single_line  = true;   /* LIVE (single-line) vs LOG (multi-line CSV) */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */
static bool  TLC_SetGS(uint8_t channel, uint16_t value);
static float LDR_ReadPercentFromDma(void);
static void  Uart_Print(const char *msg);
static void  Print_CsvHeader(void);
static void  Process_Command(char *line);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* -------------------------------------------------------------------------- */
/* TLC5940 HAL Callbacks & TLC_SetGS(OUT3, u)                                 */
/* -------------------------------------------------------------------------- */

static bool Stm32_Tlc_SpiTx(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    uint32_t start_ms = HAL_GetTick();
    while (g_xlat_pending != 0U)
    {
        if ((HAL_GetTick() - start_ms) >= 5U) break;
    }
    return (HAL_SPI_Transmit(&hspi1, (uint8_t *)data, (uint16_t)len, 50U) == HAL_OK);
}

static void Stm32_Tlc_RequestLatch(void *ctx)
{
    (void)ctx;
    g_xlat_pending = 1U;
}

static bool Stm32_Tlc_ReadXerrFault(void *ctx)
{
    (void)ctx;
    return (HAL_GPIO_ReadPin(TLC_XERR_GPIO_Port, TLC_XERR_Pin) == GPIO_PIN_RESET);
}

static bool TLC_SetGS(uint8_t channel, uint16_t value)
{
    if (value > TLC5940_MAX_GS) value = TLC5940_MAX_GS;
    for (uint8_t ch = 0U; ch < TLC5940_NUM_CHANNELS; ch++)
    {
        (void)Tlc5940_SetChannel(&g_tlc, ch, (ch == channel) ? value : 0U);
    }
    return Tlc5940_Update(&g_tlc);
}

/**
 * @brief Compute DMA buffer average and relative light level:
 *        y = 100 * (1 - ADC_avg / 4095) [%]
 */
static float LDR_ReadPercentFromDma(void)
{
    uint32_t sum = 0U;
    for (size_t i = 0U; i < LDR_DMA_BUF_LEN; i++)
    {
        sum += (uint32_t)g_adc_dma_buf[i];
    }
    float adc_avg = (float)sum / (float)LDR_DMA_BUF_LEN;
    float y = 100.0f * (1.0f - (adc_avg / 4095.0f));
    if (y < 0.0f) y = 0.0f;
    if (y > 100.0f) y = 100.0f;
    return y;
}

/* -------------------------------------------------------------------------- */
/* Timer & UART Interrupt Callbacks                                           */
/* -------------------------------------------------------------------------- */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        HAL_GPIO_WritePin(TLC_BLANK_GPIO_Port, TLC_BLANK_Pin, GPIO_PIN_SET);

        if (g_xlat_pending != 0U)
        {
            HAL_GPIO_WritePin(TLC_XLAT_GPIO_Port, TLC_XLAT_Pin, GPIO_PIN_SET);
            __NOP(); __NOP(); __NOP(); __NOP();
            __NOP(); __NOP(); __NOP(); __NOP();
            HAL_GPIO_WritePin(TLC_XLAT_GPIO_Port, TLC_XLAT_Pin, GPIO_PIN_RESET);
            g_xlat_pending = 0U;
        }

        HAL_GPIO_WritePin(TLC_BLANK_GPIO_Port, TLC_BLANK_Pin, GPIO_PIN_RESET);
    }
    else if (htim->Instance == TIM14)
    {
        /* Set PID sampling flag every Ts (default 10 ms) */
        g_pid_tick = 1U;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        uint8_t ch = g_rx_byte;

        if ((ch == '\r') || (ch == '\n'))
        {
            if ((g_rx_len > 0U) && (g_cmd_ready == 0U))
            {
                g_rx_buf[g_rx_len] = '\0';
                memcpy(g_cmd_ready_buf, g_rx_buf, g_rx_len + 1U);
                g_cmd_ready = 1U;
            }
            g_rx_len = 0U;
        }
        else if ((ch == '\b') || (ch == 0x7FU))
        {
            if (g_rx_len > 0U) g_rx_len--;
        }
        else if ((ch >= 0x20U) && (ch <= 0x7EU))
        {
            if (g_rx_len < (CMD_BUF_SIZE - 1U))
            {
                g_rx_buf[g_rx_len++] = (char)ch;
            }
        }

        (void)HAL_UART_Receive_IT(&huart2, &g_rx_byte, 1U);
    }
}

/* -------------------------------------------------------------------------- */
/* UART Output & Terminal Command Parser                                      */
/* -------------------------------------------------------------------------- */

static void Uart_Print(const char *msg)
{
    if (msg != NULL)
    {
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), 100U);
    }
}

static void Print_CsvHeader(void)
{
    Uart_Print("time_ms,r,y,e,u,P,I,D,IAE,mode,aw,Ts_ms\r\n");
}

static void Process_Command(char *line)
{
    char *cmd = line;
    while ((*cmd == ' ') || (*cmd == '\t')) cmd++;
    size_t len = strlen(cmd);
    while ((len > 0U) && ((cmd[len - 1U] == ' ') || (cmd[len - 1U] == '\t'))) cmd[--len] = '\0';
    for (size_t i = 0U; i < len; i++) cmd[i] = (char)toupper((unsigned char)cmd[i]);
    if (len == 0U) return;

    float fval = 0.0f;
    unsigned int uval = 0U;
    char msg[144];

    if (strncmp(cmd, "KP", 2) == 0 && (sscanf(cmd + 2, "%f", &fval) == 1))
    {
        g_pid.kp = fval;
        (void)snprintf(msg, sizeof(msg), "# Kp = %.3f\r\n", (double)g_pid.kp);
        Uart_Print(msg);
    }
    else if (strncmp(cmd, "KI", 2) == 0 && (sscanf(cmd + 2, "%f", &fval) == 1))
    {
        g_pid.ki = fval;
        (void)snprintf(msg, sizeof(msg), "# Ki = %.3f\r\n", (double)g_pid.ki);
        Uart_Print(msg);
    }
    else if (strncmp(cmd, "KD", 2) == 0 && (sscanf(cmd + 2, "%f", &fval) == 1))
    {
        g_pid.kd = fval;
        (void)snprintf(msg, sizeof(msg), "# Kd = %.3f\r\n", (double)g_pid.kd);
        Uart_Print(msg);
    }
    else if (strncmp(cmd, "TF", 2) == 0 && (sscanf(cmd + 2, "%f", &fval) == 1))
    {
        if (fval >= g_pid.ts_s) g_pid.tf_s = fval;
        (void)snprintf(msg, sizeof(msg), "# Tf = %.4f s\r\n", (double)g_pid.tf_s);
        Uart_Print(msg);
    }
    else if (strncmp(cmd, "MAN", 3) == 0 && (sscanf(cmd + 3, "%u", &uval) == 1))
    {
        if (uval > TLC5940_MAX_GS) uval = TLC5940_MAX_GS;
        g_auto_mode = false;
        g_u_cmd = (uint16_t)uval;
        (void)TLC_SetGS(WHITE_LED_CHANNEL, g_u_cmd);
        (void)snprintf(msg, sizeof(msg), "# Mode = MANUAL, u = %u\r\n", (unsigned)g_u_cmd);
        Uart_Print(msg);
    }
    else if (strcmp(cmd, "AUTO") == 0)
    {
        /* Bumpless transfer: initialize integrator with current manual command u */
        PID_BumplessInit(&g_pid, (float)g_u_cmd, g_y_pct);
        g_auto_mode = true;
        (void)snprintf(msg, sizeof(msg),
                       "# Mode = AUTO (bumpless init I=%.1f, y=%.1f%%)\r\n",
                       (double)g_pid.i_term, (double)g_y_pct);
        Uart_Print(msg);
    }
    else if (strcmp(cmd, "AW1") == 0)
    {
        PID_SetAntiWindup(&g_pid, true);
        Uart_Print("# Anti-windup = ENABLED (AW1)\r\n");
    }
    else if (strcmp(cmd, "AW0") == 0)
    {
        PID_SetAntiWindup(&g_pid, false);
        Uart_Print("# Anti-windup = DISABLED (AW0)\r\n");
    }
    else if (strcmp(cmd, "RST") == 0)
    {
        PID_Reset(&g_pid);
        Uart_Print("# Integrator (I), Derivative (D) and IAE reset to 0.\r\n");
    }
    else if (strncmp(cmd, "TS", 2) == 0 && (sscanf(cmd + 2, "%u", &uval) == 1))
    {
        if (uval < 5U) uval = 5U;
        if (uval > 1000U) uval = 1000U;
        g_ts_ms = uval;
        TIM14_SetPeriodMs(g_ts_ms);
        PID_SetSampleTime(&g_pid, (float)g_ts_ms * 0.001f);
        /* Adjust decimation so serial rate stays ~10..20 Hz */
        g_decimation = (g_ts_ms <= 20U) ? 5U : 1U;
        (void)snprintf(msg, sizeof(msg), "# Ts = %lu ms (dec=%lu)\r\n",
                       (unsigned long)g_ts_ms, (unsigned long)g_decimation);
        Uart_Print(msg);
    }
    else if (strncmp(cmd, "DEC", 3) == 0 && (sscanf(cmd + 3, "%u", &uval) == 1))
    {
        g_decimation = (uval < 1U) ? 1U : uval;
        (void)snprintf(msg, sizeof(msg), "# Decimation = %lu\r\n", (unsigned long)g_decimation);
        Uart_Print(msg);
    }
    else if ((cmd[0] == 'R') && (sscanf(cmd + 1, "%f", &fval) == 1))
    {
        if (fval < 0.0f) fval = 0.0f;
        if (fval > 100.0f) fval = 100.0f;
        g_setpoint_r = fval;
        (void)snprintf(msg, sizeof(msg), "# Setpoint r = %.1f%%\r\n", (double)g_setpoint_r);
        Uart_Print(msg);
    }
    else if (strcmp(cmd, "LIVE") == 0)
    {
        g_tx_enabled  = true;
        g_single_line = true;
        Print_CsvHeader();
    }
    else if (strcmp(cmd, "LOG") == 0)
    {
        g_tx_enabled  = true;
        g_single_line = false;
        Uart_Print("# CSV multi-linie activat.\r\n");
        Print_CsvHeader();
    }
    else if (strcmp(cmd, "STOP") == 0)
    {
        g_tx_enabled = false;
        Uart_Print("# Afisare oprita. Scrie LIVE sau LOG.\r\n");
    }
    else if ((strcmp(cmd, "HELP") == 0) || (strcmp(cmd, "?") == 0))
    {
        Uart_Print("# Comenzi: R<0..100> | KP<v> | KI<v> | KD<v> | MAN<0..4095> | AUTO | AW1/AW0 | RST | TS<10|50|100> | LIVE | LOG | STOP\r\n");
    }
    else
    {
        Uart_Print("# Comanda necunoscuta. Scrie HELP.\r\n");
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    /* 1. Initialize all peripherals (DMA before ADC!) */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_ADC1_Init();
    MX_SPI1_Init();
    MX_TIM1_Init();
    MX_TIM3_Init();
    MX_TIM14_Init();
    MX_USART2_UART_Init();

    /* USER CODE BEGIN 2 */
    HAL_GPIO_WritePin(TLC_DCPRG_GPIO_Port, TLC_DCPRG_Pin, GPIO_PIN_RESET);

    /* 2. Start ADC1 calibration + Circular DMA (96 samples ≈ 1 PWM period) */
    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) Error_Handler();
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc_dma_buf, LDR_DMA_BUF_LEN) != HAL_OK) Error_Handler();

    /* 3. Start TIM3 (4096 pulses -> BLANK) before TIM1 (4 MHz GSCLK) */
    if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) Error_Handler();

    /* 4. Initialize TLC5940 & Discrete PID controller (Ts = 10 ms, Tf = 50 ms) */
    Tlc5940_Hw_t tlc_hw = {
        .spi_transmit    = Stm32_Tlc_SpiTx,
        .request_latch   = Stm32_Tlc_RequestLatch,
        .read_xerr_fault = Stm32_Tlc_ReadXerrFault,
        .ctx             = NULL
    };
    if (!Tlc5940_Init(&g_tlc, &tlc_hw)) Error_Handler();

    PID_Init(&g_pid,
             40.0f,    /* Default Kp */
             120.0f,   /* Default Ki */
             1.0f,     /* Default Kd */
             0.010f,   /* Ts = 10 ms */
             0.050f,   /* Tf = 50 ms */
             0.0f,     /* u_min */
             4095.0f); /* u_max */

    /* 5. Start UART2 RX interrupt and TIM14 PID loop timer (10 ms) */
    (void)HAL_UART_Receive_IT(&huart2, &g_rx_byte, 1U);
    if (HAL_TIM_Base_Start_IT(&htim14) != HAL_OK) Error_Handler();

    Uart_Print("\r\n# ========================================================================\r\n");
    Uart_Print("# Lab 5: Reglare PID iluminare (LED1 TLC5940 OUT3 + LDR ADC1/DMA PA0)\r\n");
    Uart_Print("# Ts=10ms | N_DMA=96 (~1.04ms=1xPWM) | Kp=40 Ki=120 Kd=1 Tf=0.05s | AW1\r\n");
    Uart_Print("# Comenzi: R<%> | KP/KI/KD<v> | MAN<u> | AUTO | AW1/AW0 | RST | TS<ms> | LOG\r\n");
    Uart_Print("# ========================================================================\r\n");
    Print_CsvHeader();
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* Handle terminal commands received via UART2 RX interrupt */
        if (g_cmd_ready != 0U)
        {
            char local_cmd[CMD_BUF_SIZE];
            memcpy(local_cmd, g_cmd_ready_buf, sizeof(local_cmd));
            g_cmd_ready = 0U;
            Uart_Print("\r\n");
            Process_Command(local_cmd);
        }

        /* Execute discrete PID step every Ts (TIM14 flag) */
        if (g_pid_tick != 0U)
        {
            g_pid_tick = 0U;

            /* 1. Read filtered light intensity y [%] from circular DMA buffer */
            g_y_pct = LDR_ReadPercentFromDma();

            /* 2. Compute control u[k] and update TLC5940 OUT3 (LED1) */
            if (g_auto_mode)
            {
                g_u_cmd = PID_UpdateU12(&g_pid, g_setpoint_r, g_y_pct);
                (void)TLC_SetGS(WHITE_LED_CHANNEL, g_u_cmd);
            }
            else
            {
                /* In manual mode, keep tracking error for visibility */
                g_pid.last_error = g_setpoint_r - g_y_pct;
            }

            /* 3. Decimated CSV telemetry over UART2 */
            g_dec_counter++;
            if (g_tx_enabled && (g_dec_counter >= g_decimation) && (!g_single_line || (g_rx_len == 0U)))
            {
                g_dec_counter = 0U;
                char line[192];
                const char *prefix = g_single_line ? "\r" : "";
                const char *eol    = g_single_line ? "   " : "\r\n";

                (void)snprintf(line, sizeof(line),
                               "%s%7lu,%5.1f,%5.1f,%6.1f,%4u,%7.1f,%7.1f,%6.1f,%7.2f,%s,%s,%lu%s",
                               prefix,
                               (unsigned long)HAL_GetTick(),
                               (double)g_setpoint_r,
                               (double)g_y_pct,
                               (double)g_pid.last_error,
                               (unsigned)g_u_cmd,
                               (double)g_pid.p_term,
                               (double)g_pid.i_term,
                               (double)g_pid.d_term,
                               (double)g_pid.iae,
                               g_auto_mode ? "AUTO" : "MAN ",
                               g_pid.aw_enabled ? "AW1" : "AW0",
                               (unsigned long)g_ts_ms,
                               eol);
                Uart_Print(line);
            }
        }
    }
    /* USER CODE END WHILE */
}

/**
  * @brief System Clock Configuration (64 MHz SYSCLK from HSI16 + PLL)
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSIDiv              = RCC_HSI_DIV1;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM            = RCC_PLLM_DIV1;
    RCC_OscInitStruct.PLL.PLLN            = 8;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ            = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR            = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) { (void)file; (void)line; }
#endif
