# Lucrarea de laborator nr. 1 — Control ON/OFF în buclă deschisă (Actuator: Lumină)

Proiect realizat pentru placa **STM32 NUCLEO-G071RB** (`STM32G071RBT6`), integrat cu **STM32CubeMX** și **VS Code + PlatformIO** (`framework = stm32cube`).

## Obiective îndeplinite

1. **Configurare hardware și GPIO compatibilă STM32CubeMX** ([Lab_1.ioc](Lab_1.ioc), `Core/Inc`, `Core/Src`):
   - Ceas sistem: `64 MHz` (HSI `16 MHz` + PLL).
   - `PA5` (`LIGHT_ACTUATOR` / pinul `D13` pe `CN5` și LED-ul integrat `LD4`): ieșire digitală Push-Pull, stare inițială `LOW` (`OFF`).
   - `PC13` (`USER_BTN` / buton `B1`): intrare digitală (activ pe `LOW` pe placa NUCLEO-G071RB).
   - `PA2` / `PA3` (`USART2` ST-LINK VCP): `115200 8N1` pentru comenzi din terminal (`on` / `off`) și diagnosticare.
2. **Bibliotecă proprie independentă de STM32** (`lib/LightActuator/`):
   - Zero dependențe de STM32 sau HAL (doar C standard: `<stdint.h>`, `<stdbool.h>`, `<stddef.h>`).
   - Folosește inversarea dependențelor (interfața de callback-uri `Light_HwInterface_t`: `write_pin`, `read_pin`, `get_tick_ms`, `ctx`).
   - Suportă polaritate `ACTIVE_HIGH` / `ACTIVE_LOW`, control ON/OFF/Toggle, contorizare tranziții, impuls temporizat în buclă deschisă (`Light_PulseOn`) și ciclu automat periodic ON/OFF (`Light_StartAutoCycle`).
3. **Wrapper STM32 HAL** (`Core/Inc/light_hal_wrapper.h`, `Core/Src/light_hal_wrapper.c`):
   - Conectează biblioteca `LightActuator` la `HAL_GPIO_WritePin`, `HAL_GPIO_ReadPin` și `HAL_GetTick`.
   - Include un wrapper software cu debounce pentru butonul `USER_BTN` (`PC13`), cu detecție pentru apăsare scurtă (`50 ms` debounce) și apăsare lungă (`>= 1000 ms`).
4. **Control ON/OFF în buclă deschisă** (`Core/Src/main.c`):
   - **Auto-test la pornire**: 3 cicluri ON/OFF (`200 ms` ON / `200 ms` OFF), urmate de starea `OFF`.
   - **Apăsare scurtă `USER_BTN` (`PC13`)**: comută starea actuatorului Lumină (`ON` ↔ `OFF`).
   - **Apăsare lungă `USER_BTN` (`>= 1 s`)**: pornește / oprește ciclul automat ON/OFF în buclă deschisă (`1000 ms` ON / `1000 ms` OFF).
   - **Comenzi din terminal / Serial Monitor (`115200` baud):** tastează **`on`** + Enter (aprinde LED-ul), **`off`** + Enter (stinge LED-ul), **`toggle`**, **`pulse`** (impuls ON 3 s), **`auto`** (ciclu automat 1 s / 1 s), **`status`**, **`help`**.

## Structura proiectului

```text
Lab_1/
├── Lab_1.ioc                                 # Configurație STM32CubeMX (NUCLEO-G071RB)
├── platformio.ini                            # Configurație PlatformIO (include_dir=Core/Inc, src_dir=Core/Src)
├── Core/
│   ├── Inc/
│   │   ├── main.h                            # Definiții pini (PA5, PC13, PA2/PA3)
│   │   ├── gpio.h / usart.h                  # Prototipuri inițializare periferice CubeMX
│   │   ├── stm32g0xx_hal_conf.h              # Configurație module STM32G0 HAL
│   │   ├── stm32g0xx_it.h                    # Prototipuri rutine de întrerupere
│   │   └── light_hal_wrapper.h               # Wrapper STM32 HAL pentru LightActuator + buton
│   └── Src/
│       ├── main.c                            # Aplicația principală de control ON/OFF
│       ├── gpio.c / usart.c                  # Inițializare GPIO și USART2 (stil CubeMX)
│       ├── stm32g0xx_hal_msp.c               # Inițializare MSP
│       ├── stm32g0xx_it.c                    # SysTick_Handler -> HAL_IncTick()
│       └── light_hal_wrapper.c               # Implementare wrapper STM32 HAL
├── lib/
│   └── LightActuator/                        # Bibliotecă C independentă de platformă
│       ├── library.json
│       ├── include/light_actuator.h
│       └── src/light_actuator.c
└── test/
    └── test_light_actuator/
        └── test_light_actuator.c             # Teste unitare cu mock GPIO & tick
```

## Compilare, încărcare și testare

```powershell
# Compilare firmware pentru NUCLEO-G071RB
pio run

# Încărcare pe placa NUCLEO-G071RB (conectată prin ST-LINK)
pio run --target upload

# Monitorizare serială (115200 baud)
pio device monitor
```

> **Notă integrare STM32CubeMX + PlatformIO:** PlatformIO include automat `startup_stm32g071xx.S` și `system_stm32g0xx.c` din pachetul `framework-stm32cubeg0`, astfel că nu este necesară duplicarea acestora în `Core/Src`.
