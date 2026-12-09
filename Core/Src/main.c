/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Milestone 4 - Emergency Stop using Binary Semaphore
  *                  STM32F401RE Carrier Board
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PTD */

typedef struct
{
    uint16_t adc_raw;
    uint8_t pot_pct;
    uint32_t timestamp_ms;
} SensorMsg_t;

/* USER CODE END PTD */


/* USER CODE BEGIN PV */

/* RTOS task handles */
static osThreadId_t heartbeatHandle;
static osThreadId_t sensorHandle;
static osThreadId_t telemetryAlarmHandle;
static osThreadId_t emergencyHandle;

/* RTOS queue and synchronization handles */
static osMessageQueueId_t sensorQueueHandle;
static osMutexId_t uartMutexHandle;
static osSemaphoreId_t estopSemHandle;

/* System mute state */
static volatile uint8_t g_system_muted = 0;

/* Heartbeat task */
static const osThreadAttr_t heartbeat_attr = {
    .name = "Heartbeat",
    .stack_size = 256 * 4,
    .priority = (osPriority_t)osPriorityLow
};

/* Sensor producer task */
static const osThreadAttr_t sensor_attr = {
    .name = "SensorProd",
    .stack_size = 512 * 4,
    .priority = (osPriority_t)osPriorityNormal
};

/* Telemetry consumer task */
static const osThreadAttr_t telem_attr = {
    .name = "TelemCons",
    .stack_size = 512 * 4,
    .priority = (osPriority_t)osPriorityAboveNormal
};

/* Emergency task */
static const osThreadAttr_t emergency_attr = {
    .name = "Emergency",
    .stack_size = 512 * 4,
    .priority = (osPriority_t)osPriorityHigh
};

/* UART mutex attributes */
static const osMutexAttr_t uartMutex_attr = {
    .name = "uartMutex",
    .attr_bits = osMutexPrioInherit
};

/* USER CODE END PV */


/* Private function prototypes -----------------------------------------------*/

void SystemClock_Config(void);

static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);

/* USER CODE BEGIN PFP */

void HeartbeatTask(void *argument);
void SensorProducerTask(void *argument);
void TelemetryAlarmTask(void *argument);
void EmergencyTask(void *argument);

void App_RTOS_Init(void);

/* USER CODE END PFP */


/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


/* ============================================================
   MUTEX-SAFE UART FUNCTION
   ============================================================ */

static void UART_Print_Safe(const char *s)
{
    if ((osKernelGetState() == osKernelRunning) &&
        (uartMutexHandle != NULL))
    {
        if (osMutexAcquire(uartMutexHandle, osWaitForever) == osOK)
        {
            HAL_UART_Transmit(&huart2,
                              (uint8_t *)s,
                              (uint16_t)strlen(s),
                              HAL_MAX_DELAY);

            osMutexRelease(uartMutexHandle);
        }
    }
    else
    {
        HAL_UART_Transmit(&huart2,
                          (uint8_t *)s,
                          (uint16_t)strlen(s),
                          HAL_MAX_DELAY);
    }
}


/* ============================================================
   ADC POTENTIOMETER READING
   ============================================================ */

static uint16_t Read_Pot_Raw(void)
{
    uint16_t val = 0;

    HAL_ADC_Start(&hadc1);

    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
    {
        val = (uint16_t)HAL_ADC_GetValue(&hadc1);
    }

    HAL_ADC_Stop(&hadc1);

    return val;
}


/* ============================================================
   HEARTBEAT TASK
   ============================================================ */

void HeartbeatTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);

        osDelay(200);
    }
}


/* ============================================================
   SENSOR PRODUCER TASK
   ============================================================ */

void SensorProducerTask(void *argument)
{
    (void)argument;

    SensorMsg_t msg;

    for (;;)
    {
        msg.adc_raw = Read_Pot_Raw();

        msg.pot_pct = (uint8_t)
        (((uint32_t)msg.adc_raw * 100u) / 4095u);

        msg.timestamp_ms = osKernelGetTickCount();

        /* Send sensor data to FIFO queue */
        osMessageQueuePut(sensorQueueHandle,
                          &msg,
                          0,
                          10);

        osDelay(250);
    }
}


/* ============================================================
   TELEMETRY AND ALARM TASK
   ============================================================ */

void TelemetryAlarmTask(void *argument)
{
    (void)argument;

    SensorMsg_t rx;

    char buf[128];

    for (;;)
    {
        /* Wait for sensor data from queue */
        if (osMessageQueueGet(sensorQueueHandle,
                              &rx,
                              NULL,
                              osWaitForever) == osOK)
        {
            uint32_t free_stk =
                osThreadGetStackSpace(telemetryAlarmHandle);

            snprintf(buf,
                     sizeof(buf),
                     "[QUEUE RX t=%lu ms] ADC=%4u | Pot=%3u%% | StackFree=%lu B\r\n",
                     (unsigned long)rx.timestamp_ms,
                     rx.adc_raw,
                     rx.pot_pct,
                     (unsigned long)free_stk);

            UART_Print_Safe(buf);

            /* Alarm only when system is not muted */
            if ((rx.pot_pct > 70u) && (!g_system_muted))
            {
                UART_Print_Safe(
                    "[ALARM] Threshold > 70%! Pulsing Buzzer + RGB_RED...\r\n"
                );

                /* Buzzer ON */
                HAL_GPIO_WritePin(GPIOA,
                                  GPIO_PIN_4,
                                  GPIO_PIN_SET);

                /* Red LED ON */
                HAL_GPIO_WritePin(GPIOC,
                                  GPIO_PIN_0,
                                  GPIO_PIN_SET);

                osDelay(120);

                /* Buzzer OFF */
                HAL_GPIO_WritePin(GPIOA,
                                  GPIO_PIN_4,
                                  GPIO_PIN_RESET);

                /* Red LED OFF */
                HAL_GPIO_WritePin(GPIOC,
                                  GPIO_PIN_0,
                                  GPIO_PIN_RESET);
            }
        }
    }
}


/* ============================================================
   EMERGENCY TASK
   ============================================================ */

void EmergencyTask(void *argument)
{
    (void)argument;

    uint32_t last_isr_tick = 0;

    for (;;)
    {
        /* Wait until emergency button releases semaphore */
        if (osSemaphoreAcquire(estopSemHandle,
                               osWaitForever) == osOK)
        {
            uint32_t now = osKernelGetTickCount();

            /* Software anti-bounce protection */
            if ((now - last_isr_tick) >= 150u)
            {
                last_isr_tick = now;

                /* Toggle mute state */
                g_system_muted ^= 1u;

                if (g_system_muted)
                {
                    /* Immediately switch OFF buzzer */
                    HAL_GPIO_WritePin(GPIOA,
                                      GPIO_PIN_4,
                                      GPIO_PIN_RESET);

                    /* Immediately switch OFF red LED */
                    HAL_GPIO_WritePin(GPIOC,
                                      GPIO_PIN_0,
                                      GPIO_PIN_RESET);

                    /* Mute indicator LED ON */
                    HAL_GPIO_WritePin(GPIOC,
                                      GPIO_PIN_1,
                                      GPIO_PIN_SET);

                    UART_Print_Safe(
                        "[E-STOP TASK] Semaphore Received! Outputs LOCKED SAFE.\r\n"
                    );
                }
                else
                {
                    /* Mute indicator LED OFF */
                    HAL_GPIO_WritePin(GPIOC,
                                      GPIO_PIN_1,
                                      GPIO_PIN_RESET);

                    UART_Print_Safe(
                        "[E-STOP TASK] System ARMED / Resumed.\r\n"
                    );
                }
            }
        }
    }
}


/* ============================================================
   RTOS INITIALIZATION
   ============================================================ */

void App_RTOS_Init(void)
{
    /* Create UART mutex */
    uartMutexHandle = osMutexNew(&uartMutex_attr);

    /* Create binary semaphore - initially empty */
    estopSemHandle = osSemaphoreNew(1, 0, NULL);

    /* Create sensor message queue */
    sensorQueueHandle = osMessageQueueNew(
                            4,
                            sizeof(SensorMsg_t),
                            NULL
                        );

    /* Create heartbeat task */
    heartbeatHandle = osThreadNew(
                          HeartbeatTask,
                          NULL,
                          &heartbeat_attr
                      );

    /* Create sensor producer task */
    sensorHandle = osThreadNew(
                       SensorProducerTask,
                       NULL,
                       &sensor_attr
                   );

    /* Create telemetry consumer task */
    telemetryAlarmHandle = osThreadNew(
                               TelemetryAlarmTask,
                               NULL,
                               &telem_attr
                           );

    /* Create emergency task */
    emergencyHandle = osThreadNew(
                          EmergencyTask,
                          NULL,
                          &emergency_attr
                      );

    /* Check RTOS object creation */
    if ((uartMutexHandle == NULL) ||
        (estopSemHandle == NULL) ||
        (sensorQueueHandle == NULL) ||
        (heartbeatHandle == NULL) ||
        (sensorHandle == NULL) ||
        (telemetryAlarmHandle == NULL) ||
        (emergencyHandle == NULL))
    {
        Error_Handler();
    }
}

/* USER CODE END 0 */


/* ============================================================
   MAIN FUNCTION
   ============================================================ */

int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_ADC1_Init();

    /* Initialize RTOS kernel */
    osKernelInitialize();

    /* Startup messages */
    UART_Print_Safe(
        "\r\n========================================\r\n"
    );

    UART_Print_Safe(
        " STM32F401RE - MILESTONE 4\r\n"
    );

    UART_Print_Safe(
        " Binary Semaphore + Emergency Stop\r\n"
    );

    UART_Print_Safe(
        " Queue + Mutex + RTOS Tasks\r\n"
    );

    UART_Print_Safe(
        "========================================\r\n"
    );

    /* Initialize all RTOS objects and tasks */
    App_RTOS_Init();

    /* Start scheduler */
    osKernelStart();

    while (1)
    {
    }
}


/* ============================================================
   SYSTEM CLOCK CONFIGURATION
   ============================================================ */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();

    __HAL_PWR_VOLTAGESCALING_CONFIG(
        PWR_REGULATOR_VOLTAGE_SCALE2
    );

    RCC_OscInitStruct.OscillatorType =
        RCC_OSCILLATORTYPE_HSI;

    RCC_OscInitStruct.HSIState = RCC_HSI_ON;

    RCC_OscInitStruct.HSICalibrationValue =
        RCC_HSICALIBRATION_DEFAULT;

    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;

    RCC_OscInitStruct.PLL.PLLSource =
        RCC_PLLSOURCE_HSI;

    RCC_OscInitStruct.PLL.PLLM = 16;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
    RCC_OscInitStruct.PLL.PLLQ = 7;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource =
        RCC_SYSCLKSOURCE_PLLCLK;

    RCC_ClkInitStruct.AHBCLKDivider =
        RCC_SYSCLK_DIV1;

    RCC_ClkInitStruct.APB1CLKDivider =
        RCC_HCLK_DIV2;

    RCC_ClkInitStruct.APB2CLKDivider =
        RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct,
                            FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ============================================================
   ADC1 INITIALIZATION
   ============================================================ */

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    hadc1.Instance = ADC1;

    hadc1.Init.ClockPrescaler =
        ADC_CLOCK_SYNC_PCLK_DIV4;

    hadc1.Init.Resolution =
        ADC_RESOLUTION_12B;

    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;

    hadc1.Init.ExternalTrigConvEdge =
        ADC_EXTERNALTRIGCONVEDGE_NONE;

    hadc1.Init.ExternalTrigConv =
        ADC_SOFTWARE_START;

    hadc1.Init.DataAlign =
        ADC_DATAALIGN_RIGHT;

    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;

    hadc1.Init.EOCSelection =
        ADC_EOC_SINGLE_CONV;

    if (HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    sConfig.Channel = ADC_CHANNEL_0;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ============================================================
   USART2 INITIALIZATION
   ============================================================ */

static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;

    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ============================================================
   GPIO INITIALIZATION
   ============================================================ */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable GPIO clocks */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Initial output states */
    HAL_GPIO_WritePin(GPIOA,
                      GPIO_PIN_1 | GPIO_PIN_4 | LD2_Pin,
                      GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOC,
                      GPIO_PIN_0 | GPIO_PIN_1,
                      GPIO_PIN_RESET);

    /* PA0 - Potentiometer ADC input */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;

    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA1 - Heartbeat LED */
    /* PA4 - Buzzer */
    /* LD2 - Onboard LED */
    GPIO_InitStruct.Pin =
        GPIO_PIN_1 | GPIO_PIN_4 | LD2_Pin;

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PC0 - Red LED */
    /* PC1 - Mute indicator LED */
    GPIO_InitStruct.Pin =
        GPIO_PIN_0 | GPIO_PIN_1;

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* PC13 - Onboard USER button B1 */
    GPIO_InitStruct.Pin = B1_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;

    HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

    /* EXTI interrupt priority */
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);

    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}


/* ============================================================
   EXTI CALLBACK - EMERGENCY BUTTON
   ============================================================ */

/* USER CODE BEGIN 4 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if ((GPIO_Pin == GPIO_PIN_13) &&
        (estopSemHandle != NULL))
    {
        /* Release binary semaphore from ISR */
        osSemaphoreRelease(estopSemHandle);
    }
}

/* USER CODE END 4 */


/* ============================================================
   ERROR HANDLER
   ============================================================ */

void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
    }
}


#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}

#endif
