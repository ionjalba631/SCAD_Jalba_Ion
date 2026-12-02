/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Lab 2 - LDR Light Intensity Acquisition on NUCLEO-G071RB
  *                   using ADC1 (PA0 / A0) with Circular DMA, Continuous
  *                   Conversion, moving-average buffer filtering, and UART2
  *                   telemetry at 115200 bps.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "gpio.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ldr_sensor.h"
#include "light_hal_wrapper.h"
#include <ctype.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LDR_DMA_BUF_LEN         64U     /* N = 64 samples in circular DMA buffer */
#define TELEMETRY_PERIOD_MS     500U    /* UART reporting interval (500 ms) */
#define BTN_DEBOUNCE_MS         50U
#define BTN_LONG_PRESS_MS       1000U
#define CMD_BUF_SIZE            32U
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static volatile uint16_t g_adc_dma_buf[LDR_DMA_BUF_LEN];
static volatile uint32_t g_dma_cplt_count = 0U;
static volatile uint8_t  g_dma_ready      = 0U;

static Ldr_Config_t g_ldr_cfg;
static Button_HAL_t g_user_btn;

static char     g_cmd_buf[CMD_BUF_SIZE];
static uint32_t g_cmd_len = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */
static void Uart_Print(const char *msg);
static void Ldr_PrintMeasurement(const Ldr_Measurement_t *m);
static void Uart_PollCommand(const Ldr_Measurement_t *last_meas);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief DMA transfer complete callback invoked automatically in Circular mode.
 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        g_dma_cplt_count++;
        g_dma_ready = 1U;
    }
}

static void Uart_Print(const char *msg)
{
    if (msg != NULL)
    {
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), 100U);
    }
}

static void Ldr_PrintMeasurement(const Ldr_Measurement_t *m)
{
    char buf[160];

    if (m->saturated_dark)
    {
        (void)snprintf(buf,
                       sizeof(buf),
                       "[LDR] ADC_med: %6.1f | V_LDR: %.3f V | R_LDR: >1000 kOhm | Luminozitate: %5.1f%% (ref=%.0f) | DMA: %lu\r\n",
                       (double)m->adc_avg,
                       (double)m->voltage_v,
                       (double)m->brightness_pct,
                       (double)g_ldr_cfg.adc_ref,
                       (unsigned long)g_dma_cplt_count);
    }
    else if (m->resistance_ohm >= 1000.0f)
    {
        (void)snprintf(buf,
                       sizeof(buf),
                       "[LDR] ADC_med: %6.1f | V_LDR: %.3f V | R_LDR: %6.2f kOhm | Luminozitate: %5.1f%% (ref=%.0f) | DMA: %lu\r\n",
                       (double)m->adc_avg,
                       (double)m->voltage_v,
                       (double)(m->resistance_ohm / 1000.0f),
                       (double)m->brightness_pct,
                       (double)g_ldr_cfg.adc_ref,
                       (unsigned long)g_dma_cplt_count);
    }
    else
    {
        (void)snprintf(buf,
                       sizeof(buf),
                       "[LDR] ADC_med: %6.1f | V_LDR: %.3f V | R_LDR: %6.1f Ohm  | Luminozitate: %5.1f%% (ref=%.0f) | DMA: %lu\r\n",
                       (double)m->adc_avg,
                       (double)m->voltage_v,
                       (double)m->resistance_ohm,
                       (double)m->brightness_pct,
                       (double)g_ldr_cfg.adc_ref,
                       (unsigned long)g_dma_cplt_count);
    }

    Uart_Print(buf);
}

static void Uart_ExecuteLine(char *line, const Ldr_Measurement_t *last_meas)
{
    char *cmd = line;
    while ((*cmd == ' ') || (*cmd == '\t'))
    {
        cmd++;
    }
    size_t len = strlen(cmd);
    while ((len > 0U) && ((cmd[len - 1U] == ' ') || (cmd[len - 1U] == '\t')))
    {
        cmd[--len] = '\0';
    }
    for (size_t i = 0U; i < len; i++)
    {
        cmd[i] = (char)tolower((unsigned char)cmd[i]);
    }
    if (len == 0U)
    {
        return;
    }

    if (strcmp(cmd, "cal") == 0)
    {
        if (last_meas->adc_avg >= 100.0f)
        {
            g_ldr_cfg.adc_ref = last_meas->adc_avg;
            char msg[96];
            (void)snprintf(msg,
                           sizeof(msg),
                           "[CAL] Referinta ADC_ref setata la %.1f (0%% luminozitate)\r\n",
                           (double)g_ldr_cfg.adc_ref);
            Uart_Print(msg);
        }
        else
        {
            Uart_Print("[CAL] Valoare ADC prea mica pentru referinta de intuneric.\r\n");
        }
    }
    else if (strcmp(cmd, "reset") == 0)
    {
        g_ldr_cfg.adc_ref = LDR_DEFAULT_ADC_REF;
        Uart_Print("[CAL] Referinta ADC_ref resetata la 4095.\r\n");
    }
    else if ((strcmp(cmd, "help") == 0) || (strcmp(cmd, "?") == 0))
    {
        Uart_Print("Comenzi UART: cal (seteaza ADC_ref curent) | reset (ADC_ref=4095) | help\r\n");
    }
    else
    {
        Uart_Print("[ERR] Comanda necunoscuta. Foloseste: cal | reset | help\r\n");
    }
}

static void Uart_PollCommand(const Ldr_Measurement_t *last_meas)
{
    uint8_t ch = 0U;

    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != RESET)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }

    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) == RESET)
    {
        return;
    }

    if (HAL_UART_Receive(&huart2, &ch, 1U, 10U) != HAL_OK)
    {
        return;
    }

    if ((ch == '\r') || (ch == '\n'))
    {
        if (g_cmd_len > 0U)
        {
            g_cmd_buf[g_cmd_len] = '\0';
            Uart_Print("\r\n");
            Uart_ExecuteLine(g_cmd_buf, last_meas);
            g_cmd_len = 0U;
        }
    }
    else if ((ch == '\b') || (ch == 0x7FU))
    {
        if (g_cmd_len > 0U)
        {
            g_cmd_len--;
        }
    }
    else if ((ch >= 0x20U) && (ch <= 0x7EU))
    {
        if (g_cmd_len < (CMD_BUF_SIZE - 1U))
        {
            g_cmd_buf[g_cmd_len++] = (char)ch;
        }
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* Configure the system clock (64 MHz via HSI16 + PLL) */
    SystemClock_Config();

    /* Initialize all configured peripherals (IMPORTANT: DMA before ADC!) */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_ADC1_Init();
    MX_USART2_UART_Init();

    /* USER CODE BEGIN 2 */
    Ldr_ConfigDefault(&g_ldr_cfg);

    Button_HAL_Init(&g_user_btn,
                    USER_BTN_GPIO_Port,
                    USER_BTN_Pin,
                    true,
                    BTN_DEBOUNCE_MS,
                    BTN_LONG_PRESS_MS);

    Uart_Print("\r\n================================================================\r\n");
    Uart_Print(" Lab 2: Achizitie nivel luminozitate cu LDR (ADC1 + DMA Circular)\r\n");
    Uart_Print(" Board: NUCLEO-G071RB | Pin: PA0 (A0) | R5 = 1 kOhm | N = 64\r\n");
    Uart_Print(" UART: 115200 8N1 | B1/cal = calibrare ref | reset = ref 4095\r\n");
    Uart_Print("================================================================\r\n");

    /* Run internal STM32G0 ADC calibration before starting DMA */
    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
    {
        Uart_Print("[ERR] ADC1 calibration failed!\r\n");
        Error_Handler();
    }

    /* Start continuous ADC1 conversions into Circular DMA buffer */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc_dma_buf, LDR_DMA_BUF_LEN) != HAL_OK)
    {
        Uart_Print("[ERR] ADC1 DMA start failed!\r\n");
        Error_Handler();
    }

    Ldr_Measurement_t last_meas = {0};
    uint32_t last_report_ms = HAL_GetTick();
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        uint32_t now_ms = HAL_GetTick();

        /* Copy circular DMA buffer & transmit filtered telemetry every 500 ms */
        if ((g_dma_ready != 0U) && ((now_ms - last_report_ms) >= TELEMETRY_PERIOD_MS))
        {
            last_report_ms = now_ms;

            uint16_t snapshot[LDR_DMA_BUF_LEN];
            for (size_t i = 0U; i < LDR_DMA_BUF_LEN; i++)
            {
                snapshot[i] = g_adc_dma_buf[i];
            }

            if (Ldr_ProcessBuffer(&g_ldr_cfg, snapshot, LDR_DMA_BUF_LEN, &last_meas))
            {
                Ldr_PrintMeasurement(&last_meas);
            }

            /* Heartbeat indicator on LD4 (PA5) */
            HAL_GPIO_TogglePin(LIGHT_ACTUATOR_GPIO_Port, LIGHT_ACTUATOR_Pin);
        }

        /* Optional USER button (PC13): short press calibrates reference, long press resets */
        Button_Event_t btn_evt = Button_HAL_Update(&g_user_btn);
        if (btn_evt == BTN_EVENT_SHORT_PRESS)
        {
            if (last_meas.adc_avg >= 100.0f)
            {
                g_ldr_cfg.adc_ref = last_meas.adc_avg;
                char msg[96];
                (void)snprintf(msg,
                               sizeof(msg),
                               "[BTN] Referinta ADC_ref calibrata la %.1f\r\n",
                               (double)g_ldr_cfg.adc_ref);
                Uart_Print(msg);
            }
        }
        else if (btn_evt == BTN_EVENT_LONG_PRESS)
        {
            g_ldr_cfg.adc_ref = LDR_DEFAULT_ADC_REF;
            Uart_Print("[BTN] Referinta ADC_ref resetata la 4095.\r\n");
        }

        /* Poll optional UART commands ("cal", "reset", "help") */
        Uart_PollCommand(&last_meas);
    }
    /* USER CODE END WHILE */
}

/**
  * @brief System Clock Configuration (64 MHz SYSCLK from HSI16 + PLL)
  * @retval None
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
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
