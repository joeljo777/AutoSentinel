/* Airbag controller prototype: STM32F103C8T6 + MPU6050 + FreeRTOS (native API)
 *
 * MPU6050 INT --EXTI--> SensorTask --queue--> CrashTask --notify--> LogTask
 * UART 'c' = inject fake crash, 'r' = re-arm
 */

// The CHASE Continues
#include <stdio.h>
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "airbag.h"

extern I2C_HandleTypeDef  hi2c1;
extern UART_HandleTypeDef huart1;

/* ---- Pins ---- */
#define MPU_INT_PIN      GPIO_PIN_5     /* PB5, EXTI rising edge     */
#define BUZZER_PORT      GPIOB
#define BUZZER_PIN       GPIO_PIN_0     /* to transistor base        */
#define BUZZER_ON        GPIO_PIN_SET   /* RESET if active-low module */
#define BUZZER_OFF       GPIO_PIN_RESET
#define DEPLOY_PORT      GPIOA
#define DEPLOY_PIN       GPIO_PIN_1     /* external LED + resistor   */
#define HEART_PORT       GPIOC
#define HEART_PIN        GPIO_PIN_13    /* on-board LED              */

/* ---- MPU6050 ---- */
#define MPU_ADDR         (0x68 << 1)    /* AD0 low */
#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_ACCEL_CONFIG 0x1C
#define REG_INT_ENABLE   0x38
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75

/* ---- Detection ---- */
#define LSB_PER_G        2048           /* +/-16 g range */
#define THRESHOLD_G      4
#define THRESHOLD_SQ     ((uint32_t)(THRESHOLD_G * LSB_PER_G) * (THRESHOLD_G * LSB_PER_G))
#define CONFIRM_SAMPLES  3              /* consecutive samples, rejects spikes */
#define INJECT_SAMPLES   5
#define INJECT_VALUE     (8 * LSB_PER_G)

/* ---- RTOS ---- (CubeMX CMSIS_V2 config has 56 priority levels) */
#define PRIO_LOG         8
#define PRIO_SENSOR      40
#define PRIO_CRASH       48
#define QUEUE_LEN        4

#define EVT_SENSOR_OK    (1u << 0)
#define EVT_SENSOR_FAIL  (1u << 1)
#define EVT_DEPLOY       (1u << 2)
#define EVT_REARM        (1u << 3)
#define EVT_TIMEOUT      (1u << 4)

typedef struct {
    int16_t  ax, ay, az;
    uint32_t t_irq;                     /* DWT cycle count at data-ready IRQ */
} Sample_t;

static TaskHandle_t  hSensor, hCrash, hLog;
static QueueHandle_t qSamples;

static volatile uint32_t g_tIrq;
static volatile uint8_t  g_inject;      /* fake samples remaining */
static volatile uint8_t  g_rearm;
static volatile uint32_t g_dropped;     /* queue-full count */
static volatile uint32_t g_latencyUs, g_worstUs;
static volatile uint8_t  g_whoAmI;
static uint8_t           rxByte;

static HAL_StatusTypeDef mpuWrite(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10);
}

static int mpuInit(void)
{
    uint8_t id = 0;

    vTaskDelay(pdMS_TO_TICKS(100));
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_WHO_AM_I,
                         I2C_MEMADD_SIZE_8BIT, &id, 1, 10) != HAL_OK) return 0;
    g_whoAmI = id;
    if (id != 0x68 && id != 0x70) return 0;     /* 0x70: common MPU6500 clone */

    if (mpuWrite(REG_PWR_MGMT_1, 0x01) != HAL_OK) return 0;  /* wake, gyro PLL */
    vTaskDelay(pdMS_TO_TICKS(50));
    if (mpuWrite(REG_CONFIG, 0x01) != HAL_OK) return 0;      /* DLPF on, 1 kHz */
    if (mpuWrite(REG_SMPLRT_DIV, 0x00) != HAL_OK) return 0;
    if (mpuWrite(REG_ACCEL_CONFIG, 0x18) != HAL_OK) return 0;/* +/-16 g */
    return mpuWrite(REG_INT_ENABLE, 0x01) == HAL_OK;         /* data-ready IRQ */
}

static void SensorTask(void *arg)
{
    uint8_t raw[6];
    Sample_t s;
    (void)arg;

    if (!mpuInit()) {
        xTaskNotify(hLog, EVT_SENSOR_FAIL, eSetBits);
        vTaskSuspend(NULL);
    }
    xTaskNotify(hLog, EVT_SENSOR_OK, eSetBits);

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);      /* wait for EXTI */
        s.t_irq = g_tIrq;

        if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_ACCEL_XOUT_H,
                             I2C_MEMADD_SIZE_8BIT, raw, 6, 5) != HAL_OK) continue;

        s.ax = (int16_t)((raw[0] << 8) | raw[1]);
        s.ay = (int16_t)((raw[2] << 8) | raw[3]);
        s.az = (int16_t)((raw[4] << 8) | raw[5]);

        if (g_inject) {                               /* test hook */
            s.ax = INJECT_VALUE;
            g_inject--;
        }

        if (xQueueSend(qSamples, &s, 0) != pdPASS) g_dropped++;
    }
}

static void CrashTask(void *arg)
{
    Sample_t s;
    uint8_t hits = 0, deployed = 0, faulted = 0;
    (void)arg;

    /* wait for the first sample so sensor start-up is not reported as a fault */
    xQueuePeek(qSamples, &s, portMAX_DELAY);

    for (;;) {
        if (xQueueReceive(qSamples, &s, pdMS_TO_TICKS(100)) != pdPASS) {
            if (!faulted) xTaskNotify(hLog, EVT_TIMEOUT, eSetBits);
            faulted = 1;
            hits = 0;
            continue;
        }
        faulted = 0;

        if (g_rearm) {
            g_rearm = 0;
            deployed = 0;
            hits = 0;
            HAL_GPIO_WritePin(DEPLOY_PORT, DEPLOY_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, BUZZER_OFF);
            xTaskNotify(hLog, EVT_REARM, eSetBits);
        }
        if (deployed) continue;                       /* latched: fire once */

        uint32_t magSq = (uint32_t)((int32_t)s.ax * s.ax)
                       + (uint32_t)((int32_t)s.ay * s.ay)
                       + (uint32_t)((int32_t)s.az * s.az);

        hits = (magSq > THRESHOLD_SQ) ? hits + 1 : 0;

        if (hits >= CONFIRM_SAMPLES) {
            HAL_GPIO_WritePin(DEPLOY_PORT, DEPLOY_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, BUZZER_ON);

            g_latencyUs = (DWT->CYCCNT - s.t_irq) / (SystemCoreClock / 1000000u);
            if (g_latencyUs > g_worstUs) g_worstUs = g_latencyUs;
            deployed = 1;
            xTaskNotify(hLog, EVT_DEPLOY, eSetBits);
        }
    }
}

static void logLine(const char *msg)
{
    uint16_t n = 0;
    while (msg[n]) n++;
    HAL_UART_Transmit(&huart1, (uint8_t *)msg, n, 100);
}

static void LogTask(void *arg)
{
    char buf[96];
    uint32_t ev;
    (void)arg;

    logLine("\r\nAirbag controller boot. c = crash, r = re-arm\r\n");

    for (;;) {
        if (xTaskNotifyWait(0, 0xFFFFFFFFu, &ev, pdMS_TO_TICKS(500)) != pdTRUE) {
            HAL_GPIO_TogglePin(HEART_PORT, HEART_PIN);
            continue;
        }
        if (ev & (EVT_SENSOR_OK | EVT_SENSOR_FAIL)) {
            snprintf(buf, sizeof buf, "MPU %s (WHO_AM_I=0x%02X)\r\n",
                     (ev & EVT_SENSOR_OK) ? "OK, ARMED" : "FAIL", (unsigned)g_whoAmI);
            logLine(buf);
        }
        if (ev & EVT_DEPLOY) {
            snprintf(buf, sizeof buf, "DEPLOY latency=%lu us worst=%lu us dropped=%lu\r\n",
                     (unsigned long)g_latencyUs, (unsigned long)g_worstUs,
                     (unsigned long)g_dropped);
            logLine(buf);
        }
        if (ev & EVT_REARM)   logLine("RE-ARMED\r\n");
        if (ev & EVT_TIMEOUT) logLine("FAULT: no sensor data for 100 ms\r\n");
    }
}

void Airbag_Init(void)
{
    /* cycle counter for latency measurement */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, BUZZER_OFF);
    HAL_GPIO_WritePin(DEPLOY_PORT, DEPLOY_PIN, GPIO_PIN_RESET);

    qSamples = xQueueCreate(QUEUE_LEN, sizeof(Sample_t));
    configASSERT(qSamples != NULL);

    configASSERT(xTaskCreate(LogTask,    "log",    256, NULL, PRIO_LOG,    &hLog)    == pdPASS);
    configASSERT(xTaskCreate(CrashTask,  "crash",  192, NULL, PRIO_CRASH,  &hCrash)  == pdPASS);
    configASSERT(xTaskCreate(SensorTask, "sensor", 256, NULL, PRIO_SENSOR, &hSensor) == pdPASS);

    HAL_UART_Receive_IT(&huart1, &rxByte, 1);
}

/* ---- ISRs (HAL callbacks) ---- */
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    BaseType_t woken = pdFALSE;

    if (pin != MPU_INT_PIN || hSensor == NULL ||
        xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) return;

    g_tIrq = DWT->CYCCNT;
    vTaskNotifyGiveFromISR(hSensor, &woken);
    portYIELD_FROM_ISR(woken);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;
    if (rxByte == 'c') g_inject = INJECT_SAMPLES;
    if (rxByte == 'r') g_rearm = 1;
    HAL_UART_Receive_IT(&huart1, &rxByte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) HAL_UART_Receive_IT(&huart1, &rxByte, 1);
}
