/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Lab 4 - Power Measurement of a PWM-Driven Resistive Load
  *                   (TLC5940 OUT4 -> R_L = 100 Ohm) using INA219 on I2C1.
  *
  * Peripherals:
  *   - SPI1 (PA5 SCK, PA7 MOSI): 4 MHz Transmit Only Master -> TLC5940 SIN/SCLK
  *   - TIM1_CH1 (PA8):           4 MHz continuous PWM (50%) -> GSCLK + TRGO
  *   - TIM3 (Slave ITR0):        Counts EXACTLY 4096 GSCLK pulses (1.024 ms) -> BLANK/XLAT
  *   - TIM6 (100 ms IRQ):        Periodic INA219 read & CSV output over USART2
  *   - I2C1 (PB8 SCL, PB9 SDA):  100 kHz Standard mode -> INA219 (addr 0x40)
  *   - USART2 (115200, RX IRQ):  Commands: G<val> | M1 | M128 | I0 | RL | RSH | CSV | STOP
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ina219.h"
#include "tlc5940.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CMD_BUF_SIZE            48U
#define LOAD_TLC_CHANNEL        TLC5940_CH_EXT  /* OUT4 -> J1 pin 1 -> R_L */
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static Tlc5940_Handle_t  g_tlc;
static Ina219_Handle_t   g_ina;
static bool              g_ina_online = false;

static volatile uint8_t  g_xlat_pending = 0U;
static volatile uint8_t  g_sample_due   = 0U;

/* Interrupt-driven UART2 RX line buffer */
static uint8_t           g_rx_byte = 0U;
static char              g_rx_buf[CMD_BUF_SIZE];
static volatile uint32_t g_rx_len = 0U;
static char              g_cmd_ready_buf[CMD_BUF_SIZE];
static volatile uint8_t  g_cmd_ready = 0U;

/* Experiment parameters */
static uint16_t g_current_gs   = 2048U;                   /* Default D = 50% */
static float    g_i0_ma        = INA219_DEFAULT_I0_MA;    /* Measured/nominal I0 at GS=4095 */
static float    g_r_load_ohm   = INA219_DEFAULT_RL_OHM;   /* R_L = 100 Ohm */
static float    g_r_shunt_ohm  = INA219_DEFAULT_RSH_OHM;  /* R1 = R010 = 0.010 Ohm */
static bool     g_csv_enabled  = true;
static bool     g_single_line  = true;  /* Default: overwrite in place on a single line */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */
static bool TLC_SetGS(uint8_t channel, uint16_t value);
static void Uart_Print(const char *msg);
static void Print_CsvHeader(void);
static void I2C1_ScanBus(void);
static void Process_Command(char *line);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* -------------------------------------------------------------------------- */
/* STM32 HAL Callbacks for TLC5940 (SPI1 + TIM3 synchronous BLANK/XLAT)       */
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

/**
 * @brief Set single channel grayscale (all other channels = 0) and apply to TLC5940.
 */
static bool TLC_SetGS(uint8_t channel, uint16_t value)
{
    if (value > TLC5940_MAX_GS) value = TLC5940_MAX_GS;
    for (uint8_t ch = 0U; ch < TLC5940_NUM_CHANNELS; ch++)
    {
        (void)Tlc5940_SetChannel(&g_tlc, ch, (ch == channel) ? value : 0U);
    }
    g_current_gs = value;
    return Tlc5940_Update(&g_tlc);
}

/* -------------------------------------------------------------------------- */
/* STM32 HAL Callbacks for INA219 (I2C1 16-bit MSB-first)                     */
/* -------------------------------------------------------------------------- */

static bool Stm32_Ina_WriteReg16(void *ctx, uint8_t addr7, uint8_t reg, uint16_t value)
{
    (void)ctx;
    uint8_t buf[2];
    buf[0] = (uint8_t)((value >> 8U) & 0xFFU); /* MSB first */
    buf[1] = (uint8_t)(value & 0xFFU);
    return (HAL_I2C_Mem_Write(&hi2c1,
                              (uint16_t)(addr7 << 1U),
                              reg,
                              I2C_MEMADD_SIZE_8BIT,
                              buf,
                              2U,
                              50U) == HAL_OK);
}

static bool Stm32_Ina_ReadReg16(void *ctx, uint8_t addr7, uint8_t reg, uint16_t *value)
{
    (void)ctx;
    uint8_t buf[2] = {0};
    if (HAL_I2C_Mem_Read(&hi2c1,
                         (uint16_t)(addr7 << 1U),
                         reg,
                         I2C_MEMADD_SIZE_8BIT,
                         buf,
                         2U,
                         50U) != HAL_OK)
    {
        return false;
    }
    *value = (uint16_t)(((uint16_t)buf[0] << 8U) | (uint16_t)buf[1]);
    return true;
}

/* -------------------------------------------------------------------------- */
/* Timer & UART Interrupt Callbacks                                           */
/* -------------------------------------------------------------------------- */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        /* Synchronous BLANK after EXACTLY 4096 GSCLK pulses (1.024 ms @ 4 MHz) */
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
    else if (htim->Instance == TIM6)
    {
        /* 100 ms periodic trigger for INA219 measurement & CSV telemetry */
        g_sample_due = 1U;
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
/* UART Output & Command Handling                                             */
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
    Uart_Print("time_ms,GS,D,Vshunt_mV,Vbus_V,Imed_mA,P_ina_mW,P_RL_mW,P_naiv_mW,P_teor_mW,mode\r\n");
}

static void I2C1_ScanBus(void)
{
    (void)HAL_I2C_DeInit(&hi2c1);
    MX_I2C1_Init();

    GPIO_PinState scl = HAL_GPIO_ReadPin(INA_I2C_SCL_GPIO_Port, INA_I2C_SCL_Pin);
    GPIO_PinState sda = HAL_GPIO_ReadPin(INA_I2C_SDA_GPIO_Port, INA_I2C_SDA_Pin);
    char msg[128];
    (void)snprintf(msg, sizeof(msg),
                   "# I2C1 scan (PB8_SCL=%d, PB9_SDA=%d): ",
                   (scl == GPIO_PIN_SET) ? 1 : 0,
                   (sda == GPIO_PIN_SET) ? 1 : 0);
    Uart_Print(msg);

    uint8_t found = 0U;
    for (uint8_t addr = 0x08U; addr <= 0x77U; addr++)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1U), 2U, 20U) == HAL_OK)
        {
            (void)snprintf(msg, sizeof(msg), "0x%02X ", (unsigned)addr);
            Uart_Print(msg);
            found++;
            if ((addr >= 0x40U) && (addr <= 0x4FU))
            {
                g_ina.addr7 = addr;
            }
        }
    }
    if (found == 0U)
    {
        Uart_Print("NONE");
    }
    Uart_Print("\r\n");
}

static void Process_Command(char *line)
{
    char *cmd = line;
    while ((*cmd == ' ') || (*cmd == '\t')) cmd++;
    size_t len = strlen(cmd);
    while ((len > 0U) && ((cmd[len - 1U] == ' ') || (cmd[len - 1U] == '\t'))) cmd[--len] = '\0';
    for (size_t i = 0U; i < len; i++) cmd[i] = (char)toupper((unsigned char)cmd[i]);
    if (len == 0U) return;

    unsigned int uval = 0U;
    float fval = 0.0f;
    char msg[128];

    if ((cmd[0] == 'G') && (sscanf(cmd + 1, "%u", &uval) == 1))
    {
        if (uval > TLC5940_MAX_GS) uval = TLC5940_MAX_GS;
        (void)TLC_SetGS(LOAD_TLC_CHANNEL, (uint16_t)uval);
        (void)snprintf(msg, sizeof(msg),
                       "# OUT4 GS=%u (D=%.4f)\r\n",
                       (unsigned)g_current_gs,
                       (double)((float)g_current_gs / 4096.0f));
        Uart_Print(msg);
    }
    else if (strcmp(cmd, "M1") == 0)
    {
        g_ina_online = INA219_SetMode(&g_ina, INA219_MODE_M1);
        Uart_Print(g_ina_online
                       ? "# INA219 Mode = M1 (12-bit single, ~532 us, cfg=0x019F)\r\n"
                       : "# Mode M1 selectat (INA219 I2C offline!)\r\n");
    }
    else if (strcmp(cmd, "M128") == 0)
    {
        g_ina_online = INA219_SetMode(&g_ina, INA219_MODE_M128);
        Uart_Print(g_ina_online
                       ? "# INA219 Mode = M128 (128-sample avg, ~68.1 ms, cfg=0x07FF)\r\n"
                       : "# Mode M128 selectat (INA219 I2C offline!)\r\n");
    }
    else if (strcmp(cmd, "I0") == 0)
    {
        /* Measure I0 at GS=4095 in M128 mode */
        (void)TLC_SetGS(LOAD_TLC_CHANNEL, 4095U);
        (void)INA219_SetMode(&g_ina, INA219_MODE_M128);
        HAL_Delay(150U);

        Ina219_Reading_t r;
        if (INA219_ReadAll(&g_ina, &r) && (r.current_ma > 0.5f))
        {
            g_ina_online = true;
            g_i0_ma = r.current_ma;
            (void)snprintf(msg, sizeof(msg),
                           "# I0 calibrat la GS=4095: I0 = %.2f mA (teoretic 19.53 mA)\r\n",
                           (double)g_i0_ma);
            Uart_Print(msg);
        }
        else
        {
            Uart_Print("# Nu s-a putut citi I0 de la INA219 (verificati I2C/sarcina 5V).\r\n");
        }
    }
    else if (sscanf(cmd, "I0 %f", &fval) == 1)
    {
        if (fval > 0.1f)
        {
            g_i0_ma = fval;
            (void)snprintf(msg, sizeof(msg), "# I0 setat manual: %.2f mA\r\n", (double)g_i0_ma);
            Uart_Print(msg);
        }
    }
    else if (sscanf(cmd, "RL %f", &fval) == 1)
    {
        if (fval > 0.1f)
        {
            g_r_load_ohm = fval;
            (void)snprintf(msg, sizeof(msg), "# RL setat: %.2f Ohm\r\n", (double)g_r_load_ohm);
            Uart_Print(msg);
        }
    }
    else if (sscanf(cmd, "RSH %f", &fval) == 1)
    {
        if (fval > 0.0001f)
        {
            g_r_shunt_ohm = fval;
            g_ina_online = INA219_Init(&g_ina, &g_ina.hw, INA219_ADDR_7BIT_DEFAULT,
                                       g_r_shunt_ohm, INA219_DEFAULT_I_LSB_A, g_ina.mode);
            (void)snprintf(msg, sizeof(msg), "# RSH=%.4f Ohm -> Cal=%u\r\n",
                           (double)g_r_shunt_ohm, (unsigned)g_ina.cal_reg);
            Uart_Print(msg);
        }
    }
    else if (strcmp(cmd, "CSV") == 0)
    {
        g_csv_enabled = true;
        g_single_line = true;
        Print_CsvHeader();
    }
    else if (strcmp(cmd, "LOG") == 0)
    {
        g_csv_enabled = true;
        g_single_line = false;
        Uart_Print("# Mod LOG CSV multi-linie activat (pentru captura 100 citiri M1).\r\n");
        Print_CsvHeader();
    }
    else if (strcmp(cmd, "LIVE") == 0)
    {
        g_csv_enabled = true;
        g_single_line = true;
        Print_CsvHeader();
    }
    else if (strcmp(cmd, "SCAN") == 0)
    {
        I2C1_ScanBus();
        g_ina_online = INA219_Init(&g_ina, &g_ina.hw, g_ina.addr7,
                                   g_r_shunt_ohm, INA219_DEFAULT_I_LSB_A, g_ina.mode);
    }
    else if (strcmp(cmd, "STOP") == 0)
    {
        g_csv_enabled = false;
        Uart_Print("# Afisare oprita. Scrie 'LIVE' sau 'LOG' pentru reluare.\r\n");
    }
    else if ((strcmp(cmd, "HELP") == 0) || (strcmp(cmd, "?") == 0))
    {
        Uart_Print("# Comenzi: G<0..4095> | M1 | M128 | I0 | RL <ohm> | RSH <ohm> | LIVE | LOG | STOP\r\n");
    }
    else
    {
        Uart_Print("# Comanda necunoscuta. Scrie 'HELP'.\r\n");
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
    MX_I2C1_Init();
    MX_TIM1_Init();
    MX_TIM3_Init();
    MX_TIM6_Init();
    MX_USART2_UART_Init();

    /* USER CODE BEGIN 2 */
    /* Keep DCPRG fixed LOW (EEPROM default max dot-correction) */
    HAL_GPIO_WritePin(TLC_DCPRG_GPIO_Port, TLC_DCPRG_Pin, GPIO_PIN_RESET);

    /* 2. Start TIM3 (Slave ITR0, 4096 pulses) BEFORE TIM1 (Master 4 MHz GSCLK) */
    if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) Error_Handler();

    /* 3. Initialize TLC5940 driver and set OUT4 to initial GS = 2048 (D = 50%) */
    Tlc5940_Hw_t tlc_hw = {
        .spi_transmit    = Stm32_Tlc_SpiTx,
        .request_latch   = Stm32_Tlc_RequestLatch,
        .read_xerr_fault = Stm32_Tlc_ReadXerrFault,
        .ctx             = NULL
    };
    if (!Tlc5940_Init(&g_tlc, &tlc_hw)) Error_Handler();
    (void)TLC_SetGS(LOAD_TLC_CHANNEL, g_current_gs);

    /* 4. Initialize INA219 on I2C1 (addr 0x40, R1=0.010 Ohm, I_LSB=0.1 mA, M128) */
    Ina219_Hw_t ina_hw = {
        .i2c_write_reg16 = Stm32_Ina_WriteReg16,
        .i2c_read_reg16  = Stm32_Ina_ReadReg16,
        .ctx             = NULL
    };
    g_ina_online = INA219_Init(&g_ina,
                               &ina_hw,
                               INA219_ADDR_7BIT_DEFAULT,
                               g_r_shunt_ohm,
                               INA219_DEFAULT_I_LSB_A,
                               INA219_MODE_M128);

    /* 5. Start USART2 RX interrupt and TIM6 100 ms acquisition timer */
    (void)HAL_UART_Receive_IT(&huart2, &g_rx_byte, 1U);
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) Error_Handler();

    Uart_Print("\r\n# ======================================================================\r\n");
    Uart_Print("# Lab 4: Masurarea puterii PWM (TLC5940 OUT4 + INA219 I2C1 @ 0x40)\r\n");
    Uart_Print("# GSCLK: 4 MHz (T_PWM = 1.024 ms / 976.6 Hz) | R_SH=0.010 Ohm | R_L=100 Ohm\r\n");
    {
        char info[128];
        (void)snprintf(info, sizeof(info),
                       "# INA219: %s | Cal=%u | I0=%.2f mA | Comenzi: G<val>, M1, M128, I0, STOP, CSV\r\n",
                       g_ina_online ? "ONLINE (0x40)" : "OFFLINE (verificati PB8/PB9 & SDA2/SCL2)",
                       (unsigned)g_ina.cal_reg,
                       (double)g_i0_ma);
        Uart_Print(info);
    }
    Uart_Print("# ======================================================================\r\n");
    Print_CsvHeader();
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* Handle UART command received via interrupt */
        if (g_cmd_ready != 0U)
        {
            char local_cmd[CMD_BUF_SIZE];
            memcpy(local_cmd, g_cmd_ready_buf, sizeof(local_cmd));
            g_cmd_ready = 0U;
            Uart_Print("\r\n");
            Process_Command(local_cmd);
        }

        /* 100 ms periodic measurement triggered by TIM6 */
        if (g_sample_due != 0U)
        {
            g_sample_due = 0U;

            if (g_csv_enabled && (!g_single_line || (g_rx_len == 0U)))
            {
                Ina219_Reading_t rd;
                Ina219_PwmPower_t pw;
                char line[192];
                const char *mode_str = (g_ina.mode == INA219_MODE_M1) ? "M1  " : "M128";
                const char *eol      = g_single_line ? "   " : "\r\n";
                const char *prefix   = g_single_line ? "\r" : "";
                uint32_t t_ms = HAL_GetTick();

                if (!g_ina_online)
                {
                    (void)HAL_I2C_DeInit(&hi2c1);
                    MX_I2C1_Init();
                    g_ina_online = INA219_Init(&g_ina, &ina_hw, g_ina.addr7,
                                               g_r_shunt_ohm, INA219_DEFAULT_I_LSB_A, g_ina.mode);
                }

                if (g_ina_online && INA219_ReadAll(&g_ina, &rd))
                {
                    INA219_ComputePwmPower(g_current_gs, rd.current_ma, g_i0_ma, g_r_load_ohm, &pw);
                    (void)snprintf(line, sizeof(line),
                                   "%s%7lu,%4u,%.4f,%6.3f,%5.3f,%6.2f,%6.2f,%6.2f,%6.2f,%6.2f,%s%s",
                                   prefix,
                                   (unsigned long)t_ms,
                                   (unsigned)g_current_gs,
                                   (double)pw.duty_cycle,
                                   (double)rd.v_shunt_mv,
                                   (double)rd.v_bus_v,
                                   (double)rd.current_ma,
                                   (double)rd.power_mw,
                                   (double)pw.p_rl_mw,
                                   (double)pw.p_naiv_mw,
                                   (double)pw.p_teor_mw,
                                   mode_str,
                                   eol);
                }
                else
                {
                    g_ina_online = false;
                    INA219_ComputePwmPower(g_current_gs, 0.0f, g_i0_ma, g_r_load_ohm, &pw);
                    (void)snprintf(line, sizeof(line),
                                   "%s%7lu,%4u,%.4f,  NACK, NACK,  NACK,  NACK,  NACK,  NACK,%6.2f,%s%s",
                                   prefix,
                                   (unsigned long)t_ms,
                                   (unsigned)g_current_gs,
                                   (double)pw.duty_cycle,
                                   (double)pw.p_teor_mw,
                                   mode_str,
                                   eol);
                }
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
