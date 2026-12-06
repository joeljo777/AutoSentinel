# AutoSentinel — STM32 Airbag Controller Prototype

Real-time automotive crash-detection and airbag deployment prototype built on an **STM32F103C8T6** (Blue Pill), **MPU6050** 6-axis IMU, and **FreeRTOS** (native API).

![Hardware prototype](STM32_AIRBAG/hardware.png)

## Overview

The firmware samples the MPU6050 accelerometer at **1 kHz** using hardware data-ready interrupts (`EXTI5`), evaluates crash thresholds in a high-priority FreeRTOS task using integer-only math, latches deployment outputs (`PA1` LED and `PB0` buzzer) after 3 consecutive over-threshold samples, and measures end-to-end interrupt-to-output latency with the ARM Cortex-M3 **DWT cycle counter**.

### Repository Structure

```text
AutoSentinel/
├── README.md
└── STM32_AIRBAG/                  # STM32CubeIDE project
    ├── AIRBAG.ioc                 # STM32CubeMX peripheral & FreeRTOS configuration
    ├── AIRBAG.launch              # ST-Link debug/flash launch configuration
    ├── Core/
    │   ├── Inc/
    │   │   ├── airbag.h           # Public init API (Airbag_Init)
    │   │   └── FreeRTOSConfig.h   # FreeRTOS kernel config (heap=8192, max syscall prio=5)
    │   └── Src/
    │       ├── airbag.c           # SensorTask, CrashTask, LogTask, EXTI & UART ISRs
    │       └── main.c             # HAL/clock/peripheral init and Airbag_Init() call
    ├── Drivers/                   # STM32F1xx HAL & CMSIS drivers
    ├── Middlewares/               # FreeRTOS V10.3.1 (heap_4, CMSIS_RTOS_V2 wrapper)
    ├── hardware.png               # Breadboard wiring setup
    ├── stress_test.py             # Automated UART stress-test script (pyserial)
    └── stress_results.csv         # Recorded stress-test output
```

---

## Hardware & Wiring

| Component | Pin | Blue Pill (STM32F103C8T6) | Notes |
|---|---|---|---|
| **MPU6050** | VCC / GND | 5V / GND | HW-123 breakout has an onboard regulator (use 3.3V if powering board via ST-Link 3.3V) |
| **MPU6050** | SCL / SDA | `PB6` / `PB7` | I2C1 Fast Mode (400 kHz) |
| **MPU6050** | INT | `PB5` | `GPIO_EXTI5`, rising edge, internal pull-down |
| **Deploy LED** | Anode (via 220 Ω–1 kΩ) | `PA1` | Cathode to GND |
| **Buzzer driver** | Base (via 1 kΩ) | `PB0` | Active-high by default (`BUZZER_ON = GPIO_PIN_SET`) |
| **Heartbeat LED** | Onboard LED | `PC13` | Toggles every 500 ms when idle |
| **USB-UART** | RX / TX / GND | `PA9` / `PA10` / GND | Cross TX↔RX (`USART1`: 115200 8N1) |
| **ST-Link V2** | SWDIO / SWCLK / GND / 5V | SWD header / 5V | Use `PA13` (SWDIO), `PA14` (SWCLK) |

### Power & Buzzer Safety Notes

- **Power (use one source only):** Recommended setup is ST-Link `5V` → Blue Pill `5V`, leaving ST-Link `3.3V` disconnected. If you power from ST-Link `3.3V` instead, the Blue Pill `5V` pin is unpowered—connect MPU6050 `VCC` to `3.3V`. From the USB-UART adapter, connect **only** `RX`, `TX`, and `GND` (never its `3.3V` or `5V` pins).
- **Buzzer:** Do not drive a bare 5V buzzer directly from `PB0`.
  - **Bare buzzer:** Use an NPN transistor (`BC547` or `2N2222`): `PB0` → `1 kΩ` (two `220 Ω` in series = `440 Ω` also works) → base, emitter → `GND`, buzzer between `5V` and collector (add a flyback diode across magnetic buzzers).
  - **3-pin buzzer module:** Connect signal to `PB0`. If it sounds while armed, swap `BUZZER_ON` and `BUZZER_OFF` in [`STM32_AIRBAG/Core/Src/airbag.c`](STM32_AIRBAG/Core/Src/airbag.c).
  - **LED-only testing:** Leave the buzzer disconnected; the `PA1` LED indicates deployment.

---

## Building & Flashing

The full STM32CubeIDE project is already configured and integrated in [`STM32_AIRBAG/`](STM32_AIRBAG/) (`Airbag_Init()` is called in [`main.c`](STM32_AIRBAG/Core/Src/main.c) under `USER CODE BEGIN RTOS_QUEUES`):

1. Open **STM32CubeIDE** and import [`STM32_AIRBAG`](STM32_AIRBAG/) via **File → Open Projects from File System...**
2. Build the project (**Project → Build Project**).
3. Flash/debug using the included [`AIRBAG.launch`](STM32_AIRBAG/AIRBAG.launch) configuration via ST-Link (SWD).

### CubeMX (`.ioc`) Configuration Summary

If regenerating or recreating the project from [`AIRBAG.ioc`](STM32_AIRBAG/AIRBAG.ioc):

1. **SYS:** Debug = Serial Wire; Timebase Source = `TIM4` (leaving SysTick for FreeRTOS).
2. **RCC:** HSE = Crystal/Ceramic Resonator (`8 MHz`), PLL ×9 → `SYSCLK = 72 MHz`, `APB1 = 36 MHz`, `APB2 = 72 MHz`.
3. **I2C1:** Fast Mode, `400 kHz` (`PB6` SCL, `PB7` SDA).
4. **USART1:** Asynchronous, `115200 8N1`, global interrupt enabled.
5. **GPIO:** `PB5` = `GPIO_EXTI5` (rising edge, pull-down); `PB0`, `PA1`, `PC13` = Output Push-Pull.
6. **FreeRTOS:** Interface = `CMSIS_V2` (`airbag.c` calls the native FreeRTOS API), `configTOTAL_HEAP_SIZE = 8192`, `configMAX_PRIORITIES = 56`, `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`.
7. **NVIC:** `EXTI line[9:5]` priority `5`; `USART1` priority `6` (ISRs calling FreeRTOS `FromISR` APIs must have numeric priority `>= 5`).

---

## Architecture & Firmware Design

```text
MPU6050 INT (1 kHz)
   │
   ▼  EXTI5 ISR (prio 5) — captures DWT->CYCCNT, vTaskNotifyGiveFromISR()
SensorTask (prio 40)
   │  Reads 6-byte accel via I2C1, optional UART 'c' test injection
   ▼  xQueueSend(qSamples, depth=4)
CrashTask (prio 48)
   │  Computes ax² + ay² + az² > (4g)², requires 3 consecutive hits
   │  Writes PA1 + PB0, records latency, latches until 'r'
   ▼  xTaskNotify()
LogTask (prio 8)
   └─ Prints status/latency over USART1; toggles PC13 every 500 ms idle
```

### Key Design Choices

- **Direct-to-task notification from EXTI:** `HAL_GPIO_EXTI_Callback()` records `DWT->CYCCNT` and wakes `SensorTask` with `vTaskNotifyGiveFromISR()`, avoiding semaphore overhead.
- **Task priority inversion prevention:** `CrashTask (48) > SensorTask (40) > LogTask (8)`. A queued sample preempts sensor acquisition and slow blocking `HAL_UART_Transmit` calls never delay crash evaluation.
- **Sample queue decoupling:** `qSamples` (length `4`) copies `Sample_t` (`ax, ay, az, t_irq`) from `SensorTask` to `CrashTask` and tracks overflow via `g_dropped`.
- **FPU-free crash math:** The STM32F103 (Cortex-M3) has no hardware FPU. `CrashTask` compares integer squared magnitude `ax² + ay² + az²` against `THRESHOLD_SQ` (`(4 * 2048)²` at `±16 g`) for `CONFIRM_SAMPLES = 3` consecutive samples to reject single-sample spikes without `sqrt()` or floats.
- **Sensor initialization & fault watchdog:** `mpuInit()` accepts `WHO_AM_I` `0x68` (MPU6050) and `0x70` (common MPU6500 clone), enables DLPF (`0x01`, `1 kHz` ODR), and sets `±16 g` range. `CrashTask` blocks on `xQueuePeek` until the first sample arrives, then monitors a `100 ms` receive timeout to report `"FAULT: no sensor data for 100 ms"`.
- **Cycle-accurate latency measurement:** `DWT->CYCCNT` measures elapsed cycles from the 3rd confirming sample's data-ready interrupt (`s.t_irq`) to immediately after setting `PA1`/`PB0` (the 2 prior confirmation samples add ~2 ms at `1 kHz` ODR from the initial over-threshold sample).

---

## Testing

### Interactive Serial Terminal (`115200 8N1`)

| Action | Expected UART & Hardware Behavior |
|---|---|
| Reset board | `Airbag controller boot. c = crash, r = re-arm` followed by `MPU OK, ARMED (WHO_AM_I=0x68)` (or `0x70`); `PC13` blinks every 500 ms |
| Send `c` | Injects 5 samples at `8 g` on X-axis → `PA1` LED & `PB0` buzzer turn on; prints `DEPLOY latency=<us> us worst=<us> us dropped=<n>` |
| Send `c` again | Ignored while latched (no re-trigger or extra `DEPLOY` line) |
| Send `r` | `PA1` & `PB0` turn off; prints `RE-ARMED` |
| Disconnect `PB5` (`INT`) | Prints `FAULT: no sensor data for 100 ms` |

If you see `MPU FAIL (WHO_AM_I=0x00)`, verify `PB6`/`PB7` (`SCL`/`SDA`) wiring, pull-ups, and sensor power.

### Automated Stress Test (`stress_test.py`)

[`STM32_AIRBAG/stress_test.py`](STM32_AIRBAG/stress_test.py) automates repeated deploy → latch verification → re-arm cycles over UART and logs per-cycle results to `stress_results.csv`:

```powershell
pip install pyserial
cd STM32_AIRBAG
python stress_test.py COM4 500
```

Each cycle asserts:
1. Sending `c` triggers `DEPLOY`.
2. Sending a second `c` does **not** re-trigger (latch verified).
3. Sending `r` prints `RE-ARMED`.
4. No `FAULT` or unexpected `boot` resets occur.

#### Recorded Benchmark ([`stress_results.csv`](STM32_AIRBAG/stress_results.csv))

A recorded 10-cycle hardware run in [`STM32_AIRBAG/stress_results.csv`](STM32_AIRBAG/stress_results.csv) achieved:
- **Pass rate:** `10 / 10` (`0` errors)
- **Measured IRQ-to-GPIO latency:** min `253 µs`, avg `254.0 µs`, max `257 µs`

---

## Disclaimer

This repository is an educational embedded systems prototype and is **not** an automotive safety system (not ISO 26262 / ASIL compliant). Do not connect it to a real vehicle or pyrotechnic inflator.

## **The Chase CONTINUES**
