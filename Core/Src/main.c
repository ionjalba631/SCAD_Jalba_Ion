/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - Open-loop ON/OFF Light Actuator Control
  *                   on NUCLEO-G071RB (STM32G071RBT6) via UART terminal commands
  *                   ("on" / "off") and USER button, using the platform-independent
  *                   LightActuator library and an STM32 HAL wrapper.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "light_actuator.h"
#include "light_hal_wrapper.h"
#include <ctype.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BTN_DEBOUNCE_MS         50U
#define BTN_LONG_PRESS_MS       1000U
#define AUTO_CYCLE_ON_MS        1000U
#define AUTO_CYCLE_OFF_MS       1000U
#define PULSE_DURATION_MS       3000U
#define SELF_TEST_BLINKS        3U
#define SELF_TEST_HALF_MS       200U
#define CMD_BUF_SIZE            32U
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static Light_Stm32GpioCtx_t g_light_gpio_ctx;
static Light_Handle_t       g_light;
static Button_HAL_t         g_user_btn;

static char     g_cmd_buf[CMD_BUF_SIZE];
static uint32_t g_cmd_len = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */
static void Uart_Print(const char *msg);
static void Uart_PrintPrompt(void);
static void Light_LogStatus(const char *reason);
static void Light_RunStartupSelfTest(void);
static void Uart_ExecuteLine(char *line);
static void Uart_PollTerminal(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void Uart_Print(const char *msg)
{
    if (msg != NULL)
    {
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), 100U);
    }
}

static void Uart_PrintPrompt(void)
{
    Uart_Print("> ");
}

static void Light_LogStatus(const char *reason)
{
    char buf[128];
    (void)snprintf(buf,
                   sizeof(buf),
                   "[LIGHT] %s -> State: %s | Mode: %s | Toggles: %lu\r\n",
                   (reason != NULL) ? reason : "STATUS",
                   Light_IsOn(&g_light) ? "ON" : "OFF",
                   Light_IsAutoCycleActive(&g_light) ? "AUTO_CYCLE" : "MANUAL",
                   (unsigned long)Light_GetToggleCount(&g_light));
    Uart_Print(buf);
}

static void Light_RunStartupSelfTest(void)
{
    Uart_Print("[TEST] Startup self-test (3 ON/OFF cycles)...\r\n");

    for (uint32_t i = 0U; i < SELF_TEST_BLINKS; i++)
    {
        (void)Light_TurnOn(&g_light);
        HAL_Delay(SELF_TEST_HALF_MS);
        (void)Light_TurnOff(&g_light);
        HAL_Delay(SELF_TEST_HALF_MS);
    }

    Uart_Print("[TEST] Self-test complete. Light is OFF.\r\n");
}

static void Uart_ExecuteLine(char *line)
{
    /* Trim leading whitespace */
    char *cmd = line;
    while ((*cmd == ' ') || (*cmd == '\t'))
    {
        cmd++;
    }

    /* Trim trailing whitespace and normalize to lowercase */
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

    if ((strcmp(cmd, "on") == 0) || (strcmp(cmd, "1") == 0))
    {
        (void)Light_TurnOn(&g_light);
        Light_LogStatus("CMD 'on'");
    }
    else if ((strcmp(cmd, "off") == 0) || (strcmp(cmd, "0") == 0))
    {
        (void)Light_TurnOff(&g_light);
        Light_LogStatus("CMD 'off'");
    }
    else if ((strcmp(cmd, "toggle") == 0) || (strcmp(cmd, "t") == 0))
    {
        (void)Light_Toggle(&g_light);
        Light_LogStatus("CMD 'toggle'");
    }
    else if ((strcmp(cmd, "pulse") == 0) || (strcmp(cmd, "p") == 0))
    {
        (void)Light_PulseOn(&g_light, PULSE_DURATION_MS);
        Light_LogStatus("CMD 'pulse' (3s ON)");
    }
    else if ((strcmp(cmd, "auto") == 0) || (strcmp(cmd, "a") == 0))
    {
        if (Light_IsAutoCycleActive(&g_light))
        {
            (void)Light_StopAutoCycle(&g_light);
            Light_LogStatus("CMD 'auto' (STOP)");
        }
        else
        {
            (void)Light_StartAutoCycle(&g_light, AUTO_CYCLE_ON_MS, AUTO_CYCLE_OFF_MS);
            Light_LogStatus("CMD 'auto' (START 1s/1s)");
        }
    }
    else if ((strcmp(cmd, "status") == 0) || (strcmp(cmd, "s") == 0))
    {
        Light_LogStatus("STATUS");
    }
    else if ((strcmp(cmd, "help") == 0) || (strcmp(cmd, "h") == 0) || (strcmp(cmd, "?") == 0))
    {
        Uart_Print("Commands: on | off | toggle | pulse | auto | status | help\r\n");
    }
    else
    {
        Uart_Print("[ERR] Unknown command. Type: on | off | toggle | pulse | auto | status\r\n");
    }
}

static void Uart_PollTerminal(void)
{
    uint8_t ch = 0U;

    /* Clear overrun error flag if terminal bursts characters */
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
            Uart_PrintPrompt();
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

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_USART2_UART_Init();

    /* USER CODE BEGIN 2 */
    Uart_Print("\r\n====================================================\r\n");
    Uart_Print(" Lab 1: Open-Loop ON/OFF Control - Light Actuator\r\n");
    Uart_Print(" Board: NUCLEO-G071RB | LED Pin: PA5 (D13 / LD4)\r\n");
    Uart_Print(" Terminal (115200): type 'on' or 'off' + Enter\r\n");
    Uart_Print(" Extra: toggle | pulse | auto | status | help\r\n");
    Uart_Print("====================================================\r\n");

    if (Light_HAL_Init(&g_light,
                       &g_light_gpio_ctx,
                       LIGHT_ACTUATOR_GPIO_Port,
                       LIGHT_ACTUATOR_Pin,
                       LIGHT_POLARITY_ACTIVE_HIGH,
                       LIGHT_STATE_OFF) != LIGHT_OK)
    {
        Error_Handler();
    }

    Button_HAL_Init(&g_user_btn,
                    USER_BTN_GPIO_Port,
                    USER_BTN_Pin,
                    true, /* B1 on NUCLEO-G071RB is active-low */
                    BTN_DEBOUNCE_MS,
                    BTN_LONG_PRESS_MS);

    Light_RunStartupSelfTest();
    Light_LogStatus("INIT");
    Uart_PrintPrompt();

    Light_State_t prev_state = Light_GetState(&g_light);
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* 1. Update non-blocking open-loop timed operations (pulse / auto-cycle) */
        (void)Light_Update(&g_light);

        Light_State_t curr_state = Light_GetState(&g_light);
        if (curr_state != prev_state)
        {
            prev_state = curr_state;
            Uart_Print("\r\n");
            Light_LogStatus("TIMED_UPDATE");
            Uart_PrintPrompt();
        }

        /* 2. Poll debounced USER button (PC13) */
        Button_Event_t btn_evt = Button_HAL_Update(&g_user_btn);
        if (btn_evt == BTN_EVENT_SHORT_PRESS)
        {
            (void)Light_Toggle(&g_light);
            prev_state = Light_GetState(&g_light);
            Uart_Print("\r\n");
            Light_LogStatus("BTN_SHORT (TOGGLE)");
            Uart_PrintPrompt();
        }
        else if (btn_evt == BTN_EVENT_LONG_PRESS)
        {
            Uart_Print("\r\n");
            if (Light_IsAutoCycleActive(&g_light))
            {
                (void)Light_StopAutoCycle(&g_light);
                Light_LogStatus("BTN_LONG (AUTO STOP)");
            }
            else
            {
                (void)Light_StartAutoCycle(&g_light, AUTO_CYCLE_ON_MS, AUTO_CYCLE_OFF_MS);
                Light_LogStatus("BTN_LONG (AUTO START 1s/1s)");
            }
            prev_state = Light_GetState(&g_light);
            Uart_PrintPrompt();
        }

        /* 3. Process UART terminal line commands ("on", "off", etc.) */
        Uart_PollTerminal();
        prev_state = Light_GetState(&g_light);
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

    /** Configure the main internal regulator output voltage */
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

    /** Initializes the RCC Oscillators according to the specified parameters */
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

    /** Initializes the CPU, AHB and APB buses clocks */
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

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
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
