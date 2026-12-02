/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Lab 3 - 16-Channel 12-Bit PWM Control of RGB LED (D1) and
  *                   White Power LED (LED1) using TI TLC5940 on NUCLEO-G071RB.
  *
  * Peripherals:
  *   - SPI1 (PA5 SCK, PA7 MOSI): 4 MHz Transmit Only Master -> 192-bit GS frame
  *   - TIM1_CH1 (PA8):           2 MHz continuous PWM (50% duty) -> GSCLK
  *   - TIM3 (2.05 ms IRQ):       Periodic BLANK pulse + glitch-free XLAT latch
  *   - PB0 (XLAT), PB1 (BLANK), PB10 (DCPRG=LOW), PB2 (XERR input pull-up)
  *   - USART2 (PA2/PA3, 115200): Interactive commands + channel/XERR telemetry
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "light_hal_wrapper.h"
#include "tlc5940.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ANIM_STEP_MS            20U
#define TELEMETRY_PERIOD_MS     200U
#define BTN_DEBOUNCE_MS         50U
#define BTN_LONG_PRESS_MS       1000U
#define CMD_BUF_SIZE            48U
/* USER CODE END PD */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    APP_MODE_RAINBOW_RGB = 0,
    APP_MODE_FADE_WHITE  = 1,
    APP_MODE_MANUAL      = 2
} App_Mode_t;
/* USER CODE END PTD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static Tlc5940_Handle_t  g_tlc;
static Button_HAL_t      g_user_btn;
static volatile uint8_t  g_xlat_pending = 0U;
static volatile uint32_t g_pwm_cycles   = 0U;

static App_Mode_t g_mode       = APP_MODE_RAINBOW_RGB;
static uint16_t   g_anim_phase = 0U;
static bool       g_prev_xerr  = false;

static char     g_cmd_buf[CMD_BUF_SIZE];
static uint32_t g_cmd_len = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */
static bool SetRGB(uint16_t r, uint16_t g, uint16_t b);
static bool SetWhite(uint16_t level);
static void Uart_Print(const char *msg);
static void Print_Status(const char *tag);
static void Run_DemoAnimation(void);
static void Uart_PollCommand(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* -------------------------------------------------------------------------- */
/* STM32 HAL Callbacks for TLC5940 Driver                                     */
/* -------------------------------------------------------------------------- */

static bool Stm32_Tlc_SpiTx(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;

    /* Wait until any previous latched frame is consumed by TIM3 ISR (max 5 ms) */
    uint32_t start_ms = HAL_GetTick();
    while (g_xlat_pending != 0U)
    {
        if ((HAL_GetTick() - start_ms) >= 5U)
        {
            break;
        }
    }

    return (HAL_SPI_Transmit(&hspi1, (uint8_t *)data, (uint16_t)len, 50U) == HAL_OK);
}

static void Stm32_Tlc_RequestLatch(void *ctx)
{
    (void)ctx;
    /* Flag TIM3 ISR to pulse XLAT cleanly while BLANK is HIGH */
    g_xlat_pending = 1U;
}

static bool Stm32_Tlc_ReadXerrFault(void *ctx)
{
    (void)ctx;
    /* XERR is open-drain active-LOW (with internal pull-up on PB2) */
    return (HAL_GPIO_ReadPin(TLC_XERR_GPIO_Port, TLC_XERR_Pin) == GPIO_PIN_RESET);
}

/**
 * @brief TIM3 Update ISR (every 2.05 ms -> ~488 Hz):
 *        Resets TLC5940 12-bit PWM counter via BLANK HIGH -> LOW and latches
 *        any pending 192-bit SPI frame safely during BLANK HIGH.
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        /* 1. Force all outputs OFF and reset internal 12-bit grayscale counter */
        HAL_GPIO_WritePin(TLC_BLANK_GPIO_Port, TLC_BLANK_Pin, GPIO_PIN_SET);

        /* 2. If new SPI frame was shifted in, pulse XLAT while BLANK is HIGH */
        if (g_xlat_pending != 0U)
        {
            HAL_GPIO_WritePin(TLC_XLAT_GPIO_Port, TLC_XLAT_Pin, GPIO_PIN_SET);
            __NOP(); __NOP(); __NOP(); __NOP();
            __NOP(); __NOP(); __NOP(); __NOP();
            HAL_GPIO_WritePin(TLC_XLAT_GPIO_Port, TLC_XLAT_Pin, GPIO_PIN_RESET);
            g_xlat_pending = 0U;
        }

        /* 3. Release BLANK to begin the next 4096-step GSCLK PWM cycle */
        HAL_GPIO_WritePin(TLC_BLANK_GPIO_Port, TLC_BLANK_Pin, GPIO_PIN_RESET);
        g_pwm_cycles++;
    }
}

/* -------------------------------------------------------------------------- */
/* High-level API requested by Lab 3: SetRGB() and SetWhite()                 */
/* -------------------------------------------------------------------------- */

static bool SetRGB(uint16_t r, uint16_t g, uint16_t b)
{
    return Tlc5940_SetRGB(&g_tlc, r, g, b);
}

static bool SetWhite(uint16_t level)
{
    return Tlc5940_SetWhite(&g_tlc, level);
}

/* -------------------------------------------------------------------------- */
/* UART Telemetry & Interactive Command Parser                                */
/* -------------------------------------------------------------------------- */

static void Uart_Print(const char *msg)
{
    if (msg != NULL)
    {
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), 100U);
    }
}

static const char *Mode_ToString(App_Mode_t mode)
{
    switch (mode)
    {
        case APP_MODE_RAINBOW_RGB: return "RAINBOW_RGB";
        case APP_MODE_FADE_WHITE:  return "FADE_WHITE";
        default:                   return "MANUAL";
    }
}

static void Print_Status(const char *tag)
{
    uint16_t r = Tlc5940_GetChannel(&g_tlc, TLC5940_CH_RED);
    uint16_t g = Tlc5940_GetChannel(&g_tlc, TLC5940_CH_GREEN);
    uint16_t b = Tlc5940_GetChannel(&g_tlc, TLC5940_CH_BLUE);
    uint16_t w = Tlc5940_GetChannel(&g_tlc, TLC5940_CH_WHITE);
    bool fault = Tlc5940_HasError(&g_tlc);

    char buf[192];
    (void)snprintf(buf,
                   sizeof(buf),
                   "\r[TLC5940] %-12s | Mode:%-11s | RGB=(%4u,%4u,%4u) | White=%4u (%4.1f mA) | XERR:%-11s",
                   (tag != NULL) ? tag : "STAT",
                   Mode_ToString(g_mode),
                   (unsigned)r, (unsigned)g, (unsigned)b,
                   (unsigned)w,
                   (double)Tlc5940_ComputeChannelCurrentMa(w, TLC5940_IREF_KOHM_DEFAULT),
                   fault ? "FAULT(LOW)!" : "OK");
    Uart_Print(buf);
}

static void Run_DemoAnimation(void)
{
    if (g_mode == APP_MODE_FADE_WHITE)
    {
        /* Smooth triangle wave 0 -> 4095 -> 0 on LED1 (OUT3) */
        uint16_t step = g_anim_phase % 256U;
        uint16_t level = (step < 128U) ? (uint16_t)(step * 32U) : (uint16_t)((255U - step) * 32U);
        if (level > TLC5940_MAX_GS) level = TLC5940_MAX_GS;

        (void)Tlc5940_SetChannel(&g_tlc, TLC5940_CH_RED,   0U);
        (void)Tlc5940_SetChannel(&g_tlc, TLC5940_CH_GREEN, 0U);
        (void)Tlc5940_SetChannel(&g_tlc, TLC5940_CH_BLUE,  0U);
        (void)SetWhite(level);
        g_anim_phase++;
    }
    else if (g_mode == APP_MODE_RAINBOW_RGB)
    {
        /* 3-sector RGB color wheel (R -> G -> B -> R) on D1 (OUT2/OUT1/OUT0) */
        uint16_t pos = g_anim_phase % 384U;
        uint16_t r = 0U, g = 0U, b = 0U;

        if (pos < 128U)
        {
            r = (uint16_t)((127U - pos) * 32U);
            g = (uint16_t)(pos * 32U);
        }
        else if (pos < 256U)
        {
            uint16_t p = (uint16_t)(pos - 128U);
            g = (uint16_t)((127U - p) * 32U);
            b = (uint16_t)(p * 32U);
        }
        else
        {
            uint16_t p = (uint16_t)(pos - 256U);
            b = (uint16_t)((127U - p) * 32U);
            r = (uint16_t)(p * 32U);
        }

        (void)Tlc5940_SetChannel(&g_tlc, TLC5940_CH_WHITE, 0U);
        (void)SetRGB(r, g, b);
        g_anim_phase++;
    }
}

static void Uart_ExecuteLine(char *line)
{
    char *cmd = line;
    while ((*cmd == ' ') || (*cmd == '\t')) cmd++;
    size_t len = strlen(cmd);
    while ((len > 0U) && ((cmd[len - 1U] == ' ') || (cmd[len - 1U] == '\t'))) cmd[--len] = '\0';
    for (size_t i = 0U; i < len; i++) cmd[i] = (char)tolower((unsigned char)cmd[i]);
    if (len == 0U) return;

    unsigned int v1 = 0U, v2 = 0U, v3 = 0U;

    if (sscanf(cmd, "rgb %u %u %u", &v1, &v2, &v3) == 3)
    {
        g_mode = APP_MODE_MANUAL;
        (void)SetRGB((uint16_t)v1, (uint16_t)v2, (uint16_t)v3);
        Print_Status("CMD rgb");
    }
    else if (sscanf(cmd, "white %u", &v1) == 1)
    {
        g_mode = APP_MODE_MANUAL;
        (void)SetWhite((uint16_t)v1);
        Print_Status("CMD white");
    }
    else if (strcmp(cmd, "fade") == 0)
    {
        g_mode = APP_MODE_FADE_WHITE;
        g_anim_phase = 0U;
        Print_Status("MODE fade");
    }
    else if (strcmp(cmd, "rainbow") == 0)
    {
        g_mode = APP_MODE_RAINBOW_RGB;
        g_anim_phase = 0U;
        Print_Status("MODE rainbow");
    }
    else if (strcmp(cmd, "off") == 0)
    {
        g_mode = APP_MODE_MANUAL;
        (void)Tlc5940_SetAllOff(&g_tlc);
        Print_Status("CMD off");
    }
    else if (strcmp(cmd, "status") == 0)
    {
        Print_Status("STATUS");
    }
    else if ((strcmp(cmd, "help") == 0) || (strcmp(cmd, "?") == 0))
    {
        Uart_Print("Comenzi (0..4095): rgb <r> <g> <b> | white <val> | fade | rainbow | off | status\r\n");
    }
    else
    {
        Uart_Print("[ERR] Comanda necunoscuta. Scrie 'help' pentru lista de comenzi.\r\n");
    }
}

static void Uart_PollCommand(void)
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
            Uart_ExecuteLine(g_cmd_buf);
            g_cmd_len = 0U;
        }
    }
    else if ((ch == '\b') || (ch == 0x7FU))
    {
        if (g_cmd_len > 0U) g_cmd_len--;
    }
    else if ((ch >= 0x20U) && (ch <= 0x7EU))
    {
        if (g_cmd_len < (CMD_BUF_SIZE - 1U)) g_cmd_buf[g_cmd_len++] = (char)ch;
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

    /* 1. Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_SPI1_Init();
    MX_TIM1_Init();
    MX_TIM3_Init();
    MX_USART2_UART_Init();

    /* USER CODE BEGIN 2 */
    /* Keep DCPRG fixed LOW (default maximum EEPROM dot-correction) */
    HAL_GPIO_WritePin(TLC_DCPRG_GPIO_Port, TLC_DCPRG_Pin, GPIO_PIN_RESET);

    /* 2. Start continuous 2 MHz GSCLK PWM on TIM1_CH1 (PA8) immediately */
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }

    /* 3. Start TIM3 periodic BLANK/XLAT refresh timer (2.05 ms -> ~488 Hz) */
    if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
    {
        Error_Handler();
    }

    /* 4. Initialize TLC5940 driver library with STM32 HAL callbacks */
    Tlc5940_Hw_t tlc_hw = {
        .spi_transmit    = Stm32_Tlc_SpiTx,
        .request_latch   = Stm32_Tlc_RequestLatch,
        .read_xerr_fault = Stm32_Tlc_ReadXerrFault,
        .ctx             = NULL
    };

    if (!Tlc5940_Init(&g_tlc, &tlc_hw))
    {
        Error_Handler();
    }

    Button_HAL_Init(&g_user_btn,
                    USER_BTN_GPIO_Port,
                    USER_BTN_Pin,
                    true,
                    BTN_DEBOUNCE_MS,
                    BTN_LONG_PRESS_MS);

    Uart_Print("\r\n================================================================\r\n");
    Uart_Print(" Lab 3: Control LED Alb (LED1) & RGB (D1) cu driver TLC5940\r\n");
    Uart_Print(" SPI1: PA5(SCK)/PA7(MOSI) | GSCLK: PA8(2MHz) | BLANK: PB1\r\n");
    Uart_Print(" XLAT: PB0 | DCPRG: PB10(LOW) | XERR: PB2(PU) | Imax=19.55 mA\r\n");
    Uart_Print(" UART (115200): rgb <r> <g> <b> | white <v> | fade | rainbow | off\r\n");
    Uart_Print(" Buton B1: apasare scurta schimba modul (RAINBOW / FADE / OFF)\r\n");
    Uart_Print("================================================================\r\n");

    Print_Status("INIT");

    uint32_t last_anim_ms = HAL_GetTick();
    uint32_t last_tel_ms  = HAL_GetTick();
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        uint32_t now_ms = HAL_GetTick();

        /* Update fade / rainbow animations every 20 ms */
        if ((now_ms - last_anim_ms) >= ANIM_STEP_MS)
        {
            last_anim_ms = now_ms;
            Run_DemoAnimation();
        }

        /* Monitor XERR fault pin (PB2, active-LOW) */
        bool curr_xerr = Tlc5940_HasError(&g_tlc);
        if (curr_xerr && !g_prev_xerr)
        {
            Uart_Print("\r\n[WARN] XERR activ (LOW): posibil LED defect (open/short) sau supraincalzire!\r\n");
        }
        g_prev_xerr = curr_xerr;

        /* Periodic single-line in-place UART telemetry (paused while user is typing) */
        if ((g_cmd_len == 0U) && ((now_ms - last_tel_ms) >= TELEMETRY_PERIOD_MS))
        {
            last_tel_ms = now_ms;
            Print_Status("LIVE");
        }

        /* USER button B1 cycles modes: RAINBOW_RGB -> FADE_WHITE -> MANUAL(OFF) */
        Button_Event_t btn_evt = Button_HAL_Update(&g_user_btn);
        if (btn_evt == BTN_EVENT_SHORT_PRESS)
        {
            if (g_mode == APP_MODE_RAINBOW_RGB)
            {
                g_mode = APP_MODE_FADE_WHITE;
                g_anim_phase = 0U;
            }
            else if (g_mode == APP_MODE_FADE_WHITE)
            {
                g_mode = APP_MODE_MANUAL;
                (void)Tlc5940_SetAllOff(&g_tlc);
            }
            else
            {
                g_mode = APP_MODE_RAINBOW_RGB;
                g_anim_phase = 0U;
            }
            Print_Status("BTN");
        }

        /* Process UART terminal commands */
        Uart_PollCommand();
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
