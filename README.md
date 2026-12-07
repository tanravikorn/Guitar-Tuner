# Smart Guitar Tuner (STM32 Node)

Embedded System Lab Final Project — **STM32 Real-Time Guitar Tuner** built on **NUCLEO-F411RE (`STM32F411RETx`)** running **FreeRTOS (CMSIS-RTOS v1)**.

> **Related Repository (ESP32-S3 NodeMCU / NETPIE Cloud Bridge):**  
> 🔗 [ESP32-S3 Wi-Fi Bridge & NETPIE 2020 Repo (Placeholder)](https://github.com/tanravikorn)

---

## How It Works

The STM32 handles real-time audio sampling, pitch DSP, user reference calibration, and LED tuning feedback across three FreeRTOS tasks:

1. **Audio Acquisition (`TIM2` + `ADC1` + `DMA2_Stream0`):**
   - `TIM2` triggers `ADC1` (`PA0`) at **`8 kHz`**.
   - DMA fills a `1024`-sample circular ping-pong buffer (`512` samples per half = `64 ms` per block).
2. **Pitch Estimation (`AudioTask`):**
   - Gates out quiet room noise below `NOISE_THRESHOLD` (`160` peak-to-peak ADC counts) and removes DC offset.
   - Runs **Normalized Autocorrelation** across `65–400 Hz` (`lag 19..124`) with first salient peak selection (`>= 0.85 * global_max`) and **Parabolic Interpolation** for sub-sample frequency precision.
   - Automatically matches the closest standard guitar string (`E2 82.41`, `A2 110.00`, `D3 146.83`, `G3 196.00`, `B3 246.94`, `E4 329.63 Hz`) scaled by the active `A4` reference (`auto_string_mode` / `manual_string` override flags are also prepared for Phase 2 Cloud control).
3. **Reference Pitch Control (`InputTask` + `TIM3`):**
   - Reads the `KY-040` rotary encoder (`PA6`/`PA7`) in hardware quadrature mode to adjust the `A4` reference pitch from **`415 Hz` to `450 Hz`** (`1 Hz` per detent, default `440 Hz`).
4. **Visual & Serial Feedback (`KY-009` + `LD2` + `UartTask`):**
   - **Green (`±5.0 cents`):** `IN_TUNE` (mirrored on Nucleo on-board `LD2` `PA5`)
   - **Blue (`< -5.0 cents`):** `FLAT` (tune up)
   - **Red (`> +5.0 cents`):** `SHARP` (tune down)
   - Streams telemetry over `USART2` TX DMA (`115200` baud, `8N1`):
     ```text
     KY037_PITCH: P2P=480,VALID=1,FREQ=110.05,NEAR=A2,CENTS=0.8,ZONE=IN_TUNE
     KY040_ENC: CNT=0,A4=440,AUTO=1,MAN=E2,RGB=GREEN
     ```

---

## STM32 Setup & Wiring

### 1. Hardware Wiring (`NUCLEO-F411RE` — 3.3V Logic)

| Module | Module Pin | Resistor | Nucleo Pin | STM32 Peripheral |
| :--- | :--- | :--- | :--- | :--- |
| **KY-037 Microphone** | `+` / `G` | — | `3V3` / `GND` | Power (`3.3V` only) |
| | `AO` | — | `PA0` (`A0`) | `ADC1_IN0` (`TIM2` + `DMA2_Stream0`) |
| **KY-040 Rotary Encoder** | `+` / `GND` | — | `3V3` / `GND` | Power (`3.3V`, `SW` unused) |
| | `CLK` / `DT` | — | `PA6` (`D12`) / `PA7` (`D11`) | `TIM3` Encoder Mode (`TI12`, Pull-up) |
| **KY-009 RGB LED** *(Common Cathode)* | `R` / `G` / `B` | **`1 kΩ` each** | `PA8` (`D7`) / `PA9` (`D8`) / `PA10` (`D2`) | `TIM1` PWM `CH1` / `CH2` / `CH3` |
| | `-` | — | `GND` | Ground |
| **ST-Link VCP (Debug UART)** | USB | — | `PA2` (`TX`) / `PA3` (`RX`) | `USART2` (`DMA1_Stream6`) |
| **ESP32-S3 UART Bridge** | `GPIO18` (`RXD2`) / `GPIO17` (`TXD2`) | — | `PC6` (`CN10-4`) / `PC7` (`D9`) | `USART6` (`115200` 8N1 IT) |

> **Notes:**
> - **KY-037 Calibration:** Adjust the blue potentiometer until the resting ADC average (`AVG`) sits near mid-rail (`~2097`) so guitar plucks swing symmetrically without clipping.
> - **KY-009 Protection:** Standard `KY-009` modules have no onboard current-limiting resistors; always wire series resistors (`1 kΩ` or `220 Ω`) on `R`, `G`, and `B`.

### 2. Build, Flash & Monitor (`STM32CubeIDE`)

1. Open **STM32CubeIDE** (`File` → `Open Projects from File System...`) and select this project folder (`STM32Cube FW_F4 V1.28.3` / `STM32CubeMX 6.18.1` via `Final_Project.ioc`).
2. Build the **`Debug`** configuration (`Project` → `Build Project`).
3. Connect the `NUCLEO-F411RE` via USB and Flash/Run (`Run` → `Debug` or `Run`).
4. On reset, `KY-009` blinks **Red → Green (+ `LD2`) → Blue → Off** (`300 ms` each) as a startup self-test.
5. Open a serial monitor (e.g., **Tera Term**) on the ST-Link Virtual COM Port at **`115200` baud, `8N1`** to inspect live tuning output.

---

## ESP32-S3 UART Bridge Interface (`USART6` — `115200` 8N1, 3.3V Logic)

> Connect **3 wires only** (do **not** short `3V3`/`5V` pins when both boards are USB-powered):
> - **STM32 `PC6` (`USART6_TX`, Morpho `CN10 Pin 4`)** ➔ **ESP32-S3 `GPIO18` (`RXD2`)**
> - **STM32 `PC7` (`USART6_RX`, Arduino `D9` / Morpho `CN10 Pin 19`)** ⬅ **ESP32-S3 `GPIO17` (`TXD2`)**
> - **STM32 `GND`** ↔ **ESP32-S3 `GND`**

- **STM32 → ESP32-S3 Telemetry (`4 Hz` every `250 ms`):**
  ```text
  KY037_PITCH: P2P=480,VALID=1,FREQ=110.05,NEAR=A2,CENTS=0.8,ZONE=IN_TUNE
  KY040_ENC: CNT=0,A4=440,AUTO=1,MAN=E2,RGB=GREEN
  ```
- **ESP32-S3 → STM32 Commands (line-terminated with `\n`):**
  - `MODE:AUTO` — Return to automatic string detection (`AUTO=1`)
  - `MODE:MAN` — Switch to manual string mode using the last selected string (`AUTO=0`)
  - `STR:0` .. `STR:5` (or `STR:E2` .. `STR:E4`) — Select target string (`0=E2`, `1=A2`, `2=D3`, `3=G3`, `4=B3`, `5=E4`) and automatically enter manual mode (`AUTO=0`)
  - *Note:* `A4` reference calibration (`415–450 Hz`) is adjusted locally via the `KY-040` rotary encoder; `A4:` commands over UART are ignored.
