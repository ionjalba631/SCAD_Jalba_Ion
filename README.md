# Lucrarea de laborator nr. 4 — Măsurarea puterii consumate de o sarcină rezistivă alimentată cu curent PWM (TLC5940 + INA219)

Proiect realizat pentru **NUCLEO-G071RB** (`STM32G071RBT6`) și **Standul 4** (`U6 = TLC5940`, `R10 = 2 kΩ`, `U1 = INA219` la adresa `0x40`, șunt `R1 = R010 = 10 mΩ`), cu sarcina rezistivă $R_L = 100\,\Omega$ conectată pe **`OUT4` (`J1` pin 1)**.

## Conexiuni hardware

| Semnal Stand 4 (`J4`/`H3`) | Pin NUCLEO-G071RB | Funcție |
| :--- | :--- | :--- |
| `MOSI_EXT` (`MOSI`) | **`PA7`** (`D11`) | `SPI1_MOSI` → TLC5940 `SIN` |
| `SCLK_EXT` (`SCLK`) | **`PA5`** (`D13`) | `SPI1_SCK` (4 MHz, Mode 0) |
| `XLAT_EXT` (`XLAT`) | **`PB0`** (`D10`) | Latch 192 biți (în timpul `BLANK = HIGH`) |
| `BLANK_EXT` (`BLANK`) | **`PB1`** (`CN10` pin 24) | Reset ciclu PWM la exact 4096 `GSCLK` (`TIM3` slave `ITR0`) |
| `GSCLK_EXT` (`GSCLK`) | **`PA8`** (`D7`) | `TIM1_CH1` PWM `4 MHz` (50% duty, $T_{\text{PWM}} = 1.024\,\text{ms}$) |
| `DCPRG_EXT` | **`PB10`** (`D6`) | Fixat `LOW` (dot-correction EEPROM) |
| **INA219 `SCL` (pin 5)** | **`PB8`** (`D15`) | `I2C1_SCL` (`100 kHz`) — *Atenție: pe schemă etichetele `SDA2`/`SCL2` sunt inversate! Verificați fizic!* |
| **INA219 `SDA` (pin 6)** | **`PB9`** (`D14`) | `I2C1_SDA` (`100 kHz`) |
| `GND` | **`GND`** | Masă comună |

## Periferice și algoritm

- **`TIM1` (Master, 4 MHz + `TRGO`) → `TIM3` (Slave `ITR0`, Period = 4095):** sincronizare hardware exactă la 4096 impulsuri `GSCLK` ($T_{\text{PWM}} = 1.024\,\text{ms} \approx 976.6\,\text{Hz}$).
- **`I2C1` (`PB8`/`PB9`, 100 kHz) + `lib/Ina219/`:**
  - `Cal = trunc(0.04096 / (0.0001 A × 0.010 Ω)) = 40960` ($I_{LSB} = 0.1\,\text{mA}$, $P_{LSB} = 2\,\text{mW}$).
  - **`M1`** (`0x019F`): conversie unică 12 biți (~532 µs) — evidențiază efectul de aliere.
  - **`M128`** (`0x07FF`): mediere hardware pe 128 eșantioane (~68.1 ms) — furnizează $I_{\text{med}}$.
- **`TIM6` (100 ms):** achiziție periodică și transmisie CSV prin `USART2` (`115200 bps`, cu recepție pe întrerupere):
  `time_ms,GS,D,Vshunt_mV,Vbus_V,Imed_mA,P_ina_mW,P_RL_mW,P_naiv_mW,P_teor_mW,mode`
- **Comenzi terminal:** `G410`, `G1024`, `G2048`, `G3072`, `G4095`, `M1`, `M128`, `I0`, `RL <ohm>`, `RSH <ohm>`, `CSV`, `STOP`, `HELP`.
