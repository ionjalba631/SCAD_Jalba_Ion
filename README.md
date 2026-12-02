# Lucrarea de laborator nr. 5 — Reglarea PID a nivelului de iluminare cu LED de putere (TLC5940) și fotorezistor (LDR)

Sistem de reglare în buclă închisă (*daylight harvesting*) pe placa **NUCLEO-G071RB** (`STM32G071RBT6`) și **Standul 4** (`U6 = TLC5940`, `LED1` pe `OUT3`, divizor `R5 = 1 kΩ` + `R4 = LDR03` pe `PA0`).

## Conexiuni hardware (NUCLEO-G071RB ↔ Stand 4 `J4`/`H3`)

| Semnal Stand 4 | Pin NUCLEO-G071RB | Funcție |
| :--- | :--- | :--- |
| `MOSI` (`MOSI_EXT`) | **`PA7`** (`D11`) | `SPI1_MOSI` → `TLC5940` `SIN` |
| `SCLK` (`SCLK_EXT`) | **`PA5`** (`D13`) | `SPI1_SCK` (`4 MHz`, Mode 0) |
| `XLAT` (`XLAT_EXT`) | **`PB0`** (`D10`) | Latch 192 biți (în timpul `BLANK = HIGH`) |
| `BLANK` (`BLANK_EXT`) | **`PB1`** (`CN10` pin 24) | Reset PWM la exact 4096 `GSCLK` (`TIM3` slave `ITR0`) |
| `GSCLK` (`GSCLK_EXT`) | **`PA8`** (`D7`) | `TIM1_CH1` PWM `4 MHz` ($T_{\text{PWM}} = 1.024\,\text{ms}$) |
| `DCPRG` (`DCPRG_EXT`) | **`PB10`** (`D6`) | Fixat `LOW` |
| **`LDR`** | **`PA0`** (`A0` pe `CN8`) | `ADC1_IN0` + `DMA1_Channel1` Circular ($N = 96 \approx 1.04\,\text{ms}$) |
| `GND` (+ `3V3` dacă nu există `J2`) | **`GND`** (`+ 3V3`) | Referință / logică |

## Algoritm PID discret (`lib/PidController/`)

- $y = 100 \cdot (1 - \text{ADC}_{\text{mediu}} / 4095)\,[\%]$, $e[k] = r[k] - y[k]$
- Derivată filtrată calculată pe **mărimea măsurată $y$** (fără salt la modificarea setpoint-ului):
  $$D[k] = \frac{T_f}{T_f + T_s} D[k-1] - \frac{K_d}{T_f + T_s}(y[k] - y[k-1])$$
- **Anti-windup prin integrare condiționată (clamping):** activabil/dezactivabil live (`AW1` / `AW0`)
- **Transfer bumpless `MAN → AUTO`:** inițializează $I = u_{\text{curent}}$
- **Indicator integral:** $\text{IAE} = \sum_k |e[k]| \cdot T_s$
- **Comenzi terminal (`115200 8N1`):** `R<0..100>`, `KP<v>`, `KI<v>`, `KD<v>`, `MAN<0..4095>`, `AUTO`, `AW1`, `AW0`, `RST`, `TS<10|50|100>`, `LIVE`, `LOG`, `STOP`, `HELP`.
