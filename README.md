# Airbag controller prototype (STM32F103C8T6, FreeRTOS)

## Wiring
| Part | Pin | Blue Pill |
|---|---|---|
| MPU6050 | VCC / GND | 5V (HW-123 has its own regulator) / GND |
| MPU6050 | SCL / SDA | PB6 / PB7 |
| MPU6050 | INT | PB5 |
| LED + resistor (220 ohm to 1 k) | anode side | PA1, cathode to GND |
| USB-UART | RX / TX / GND | PA9 / PA10 / GND |
| ST-Link | SWDIO / SWCLK / GND / 3.3V | SWD header |
| Buzzer driver | base via 1 k | PB0 |

**Power (use one source only):** preferred is ST-Link 5V -> Blue Pill 5V, leaving ST-Link 3.3V unconnected.
If you power from ST-Link 3.3V instead, the 5V pin is not powered, so connect MPU6050 VCC to 3.3V.
From the USB-UART connect only RX, TX and GND, not its 3.3V or 5V. 440 ohm (two 220 ohm in series) works in place of 1 k at the transistor base.

**Buzzer:** do not connect a bare 5V buzzer directly to PB0; it can draw more than the pin should supply.
- Bare buzzer: use an NPN (BC547 or 2N2222). PB0 -> 1 k -> base, emitter -> GND, buzzer between 5V and collector. Add a diode across the buzzer if it is magnetic.
- 3-pin buzzer module: connect its signal pin to PB0. If it sounds while armed, swap BUZZER_ON and BUZZER_OFF in airbag.c.
- No transistor yet: leave the buzzer off. The PA1 LED shows deployment.

## CubeIDE (.ioc) settings
1. SYS: Debug = Serial Wire; Timebase Source = TIM4.
2. RCC: HSE = Crystal. Clock: SYSCLK 72 MHz, APB1 36 MHz.
3. I2C1: Fast Mode, 400 kHz (PB6, PB7).
4. USART1: Asynchronous, 115200 8N1; enable global interrupt.
5. GPIO: PB5 = GPIO_EXTI5, rising edge, pull-down. PB0, PA1, PC13 = output push-pull.
6. FREERTOS: Interface = CMSIS_V2 (the code calls the native API). TOTAL_HEAP_SIZE = 8192.
7. NVIC: EXTI line[9:5] enabled, priority 5; USART1 priority 6.
   Numbers below 5 are not allowed for ISRs that lead to FreeRTOS calls.
8. Generate code.

## Add the code
Copy airbag.h to Core/Inc and airbag.c to Core/Src. In main.c:

    /* USER CODE BEGIN Includes */
    #include "airbag.h"

    /* USER CODE BEGIN RTOS_THREADS */
    Airbag_Init();

## Test (serial terminal, 115200)
| Step | Expected |
|---|---|
| Reset board | "MPU OK, ARMED", PC13 blinking |
| Send c | LED (and buzzer) on, "DEPLOY latency=... us" |
| Send c again | Nothing (latched) |
| Send r | Outputs off, "RE-ARMED" |
| Pull the INT wire | "FAULT: no sensor data for 100 ms" |

If you get "MPU FAIL (WHO_AM_I=0x00)", check SDA/SCL and power.

## How it works (interview notes)
- **EXTI -> task notification:** the ISR only timestamps and wakes SensorTask. It is lighter than a binary semaphore.
- **Priorities:** CrashTask > SensorTask > LogTask. A queued sample preempts at once; slow UART printing never delays detection.
- **Queue:** copies samples from SensorTask to CrashTask, decoupling acquisition from the decision.
- **NVIC vs task priority:** lower NVIC number is more urgent; higher FreeRTOS number is more urgent.
- **Detection:** squared magnitude above 4 g for 3 samples in a row; no sqrt or float on a Cortex-M3 without an FPU.
- **Latency:** measured with the DWT cycle counter, from the third sample's data-ready interrupt to the output write.
  The two earlier confirmation samples add about 2 ms from the first over-threshold sample.

## Limits
This is a learning prototype, not a safety system. It is not ISO 26262 / ASIL compliant.
Quote only latency and test counts that you have measured yourself.