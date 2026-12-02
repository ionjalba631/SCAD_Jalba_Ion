# Lucrarea de laborator nr. 2 — Achiziția nivelului de luminozitate cu fotorezistor LDR (ADC1 + DMA Circular)

Proiect realizat pe placa **STM32 NUCLEO-G071RB** (`STM32G071RBT6`), configurat compatibil **STM32CubeMX** ([Lab_2.ioc](Lab_2.ioc)) și integrat în **VS Code + PlatformIO** (`framework = stm32cube`).

## Configurare hardware

Divizor rezistiv cu $R_5 = 1\,\text{k}\Omega$ și fotorezistor LDR:

```text
3.3V (3V3 pe CN6) ───[ R5 = 1 kΩ ]───┬─── PA0 (A0 pe CN8, ADC1_IN0)
                                     │
                                 [ R_LDR ]
                                     │
                                    GND
```

**Conectare rapidă la Standul 4 (`J4`, doar 3 fire jumper):**
- **`3V3`** (NUCLEO `CN6`) → **`3.3`** (Stand 4 `J4`)
- **`GND`** (NUCLEO `CN6`) → **`GND`** (Stand 4 `J4`)
- **`A0`** (`PA0`, NUCLEO `CN8`) → **`LDR`** (Stand 4 `J4`)

*(Alternativ, pe breadboard cu un LDR extern + rezistor de `1 kΩ` legat exact ca în schema de mai sus).*

## Periferice configurate (STM32CubeMX)

- **Ceas sistem:** `64 MHz` (HSI `16 MHz` + PLL).
- **`ADC1` (`PA0` / `ADC_CHANNEL_0`):** rezoluție `12-bit` (`0..4095`), ceas sincron `PCLK/4` (`16 MHz`), `ContinuousConvMode = ENABLE`, `DMAContinuousRequests = ENABLE`, timp de eșantionare `160.5` cicluri, autocalibrare la pornire (`HAL_ADCEx_Calibration_Start`).
- **`DMA1_Channel1` (`DMA_REQUEST_ADC1`):** `Peripheral → Memory`, mod **`DMA_CIRCULAR`**, aliniere `HalfWord` (`uint16_t`), buffer de $N = 64$ eșantioane, întrerupere `DMA1_Channel1_IRQn`.
- **`USART2` (`PA2`/`PA3`, ST-LINK VCP):** `115200 8N1` pentru transmiterea rezultatelor la fiecare `500 ms`.

## Formule implementate (`lib/LdrSensor/`)

1. **Media valorilor ADC (filtrare buffer DMA, $N = 64$):**
   $$ADC_{\text{mediu}} = \frac{1}{N} \sum_{i=1}^{N} ADC_i$$
2. **Conversia ADC în tensiune:**
   $$V_{LDR} = \frac{ADC_{\text{mediu}}}{4095} \times 3.3\,\text{V}$$
3. **Calcularea rezistenței LDR ($R_5 = 1\,\text{k}\Omega$):**
   $$R_{LDR} = R_5 \times \frac{V_{LDR}}{3.3 - V_{LDR}}$$
4. **Nivelul relativ de luminozitate (%):**
   $$\text{Luminozitate (\%)} = \left(1 - \frac{ADC_{\text{mediu}}}{ADC_{\text{ref}}}\right) \times 100\%$$
   *(implicit $ADC_{\text{ref}} = 4095$; se poate calibra la referința curentă de întuneric prin apăsare scurtă pe `B1` sau comanda `cal` în terminal, și reseta prin apăsare lungă pe `B1` sau comanda `reset`).*

## Compilare, încărcare și monitorizare

```powershell
pio run                  # compilare firmware
pio run --target upload  # încărcare pe NUCLEO-G071RB (E:\)
pio device monitor       # monitor serial (COM5, 115200 bps)
```
