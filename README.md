# Lucrarea de laborator nr. 3 — Controlul LED alb de putere și LED RGB prin driverul PWM pe 16 canale TLC5940

Proiect realizat pentru **NUCLEO-G071RB** (`STM32G071RBT6`) și placa **12 BITS PWM LED DRIVER (Stand 4, `U6 = TLC5940`, `R10 = 2 kΩ`)**, în format compatibil **STM32CubeMX** ([Lab_3.ioc](Lab_3.ioc)) și **VS Code + PlatformIO**.

## Conexiuni hardware (NUCLEO-G071RB ↔ Stand 4 `J4` / `H3`)

| Semnal Stand 4 | Pin STM32 NUCLEO-G071RB | Etichetă pe placă | Funcție |
| :--- | :--- | :--- | :--- |
| `MOSI_EXT` (`MOSI`) | **`PA7`** | `D11` (`CN5`) | `SPI1_MOSI` → `SIN` (date grayscale 192 biți) |
| `SCLK_EXT` (`SCLK`) | **`PA5`** | `D13` (`CN5`) | `SPI1_SCK` → `SCLK` (4 MHz, Mode 0) |
| `XLAT_EXT` (`XLAT`) | **`PB0`** | `D10` (`CN5`) | Latch date grayscale (GPIO Output) |
| `BLANK_EXT` (`BLANK`) | **`PB1`** | `CN10` pin 24 | Blanking & reset contor 12-bit (inițial HIGH) |
| `GSCLK_EXT` (`GSCLK`) | **`PA8`** | `D7` (`CN9`) | `TIM1_CH1` PWM continuu `2 MHz` (50% duty) |
| `XERR` | **`PB2`** | `CN10` pin 22 | Monitorizare eroare LED (Input Pull-Up, activ LOW) |
| `DCPRG_EXT` | **`PB10`** | `D6` (`CN9`) | Fixat LOW (dot-correction maxim EEPROM) |
| `GND` | **`GND`** | `CN5` / `CN6` | Masă comună |

> **Notă importantă Stand 4:** Alimentează placa Stand 4 din mufa **`J2` (`12V`)** cu comutatorul **`SW1`** pe **`5V`** (sau `12V` pentru test headroom) și selectează din meniul OLED al standului modul **External** (care comută multiplexoarele `U2`/`U3` pe intrările `*_EXT`). Nu conecta `3.3V` de la NUCLEO dacă Stand 4 este alimentat din `J2`.

## Arhitectură software

- **`SPI1`** ([spi.c](Core/Src/spi.c)): Transmit Only Master, 8 biți, MSB first, Mode 0 (`CPOL=0`, `CPHA=0`), `4 MHz`.
- **`TIM1_CH1`** ([tim.c](Core/Src/tim.c)): generează `GSCLK` continuu la `2 MHz` (factor de umplere 50%).
- **`TIM3`** ([tim.c](Core/Src/tim.c), [main.c](Core/Src/main.c)): întrerupere la `2.05 ms` (`~488 Hz`), resetează contorul de 12 biți prin `BLANK` (`HIGH → LOW`) și execută `XLAT` fără artefacte vizuale atunci când s-a transmis un cadru nou.
- **`lib/Tlc5940/`** ([tlc5940.h](lib/Tlc5940/include/tlc5940.h), [tlc5940.c](lib/Tlc5940/src/tlc5940.c)): construire cadru 192 biți (`OUT15 → OUT0`), `SetRGB(r, g, b)` (`OUT2`/`OUT1`/`OUT0`), `SetWhite(level)` (`OUT3`), calcul $I_{\max} \approx 39.1 / R_{\text{IREF}} \approx 19.55\,\text{mA}$.
- **Comenzi UART (`115200 8N1`):** `rgb <r> <g> <b>`, `white <0..4095>`, `fade`, `rainbow`, `off`, `status`, `help` + butonul `B1` (`PC13`) pentru schimbarea modului.
