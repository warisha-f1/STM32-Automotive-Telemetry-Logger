#include "stm32f446xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include <stdio.h>
#include <stdint.h>
#include <string.h>

// ==================================================
// CONFIGURATION
// ==================================================

#define BUFFER_SIZE       8U
#define HALF_SIZE         4U
#define UART_TX_SIZE      512U
#define SPI_PACKET_SIZE   16U

#define OLED_ADDRESS      0x3CU
#define BUTTON_MASK       (1U << 13)
#define TRIG_MASK         (1U << 8)

#define ALARM_ACK_MS      5000U
#define CPU_MHZ           16U
#define TASK_COUNT        5U

// ==================================================
// TELEMETRY STRUCTURE
// ==================================================

typedef struct
{
    uint32_t adc_value;
    uint32_t pedal_percent;
    uint32_t distance_cm;
    uint32_t parking_status;
    uint32_t sequence_number;
    uint32_t adc_fault;
    uint32_t ultrasonic_fault;

} TelemetryData_t;

// ==================================================
// FREERTOS HANDLES
// ==================================================

static QueueHandle_t displayQueue;
static QueueHandle_t telemetryQueue;
static QueueHandle_t alarmQueue;

static SemaphoreHandle_t buttonSemaphore;
static SemaphoreHandle_t alarmMutex;

static TaskHandle_t sensorTaskHandle;
static TaskHandle_t displayTaskHandle;
static TaskHandle_t telemetryTaskHandle;
static TaskHandle_t buttonTaskHandle;
static TaskHandle_t alarmTaskHandle;

// ==================================================
// ADC AND DMA VARIABLES
// ==================================================

volatile uint16_t adc_buffer[BUFFER_SIZE];

volatile uint32_t adc_value = 0;
volatile uint32_t pedal_percent = 0;

volatile uint32_t half_transfer_count = 0;
volatile uint32_t full_transfer_count = 0;

volatile uint32_t dma_error_count = 0;
volatile uint32_t dma_fault = 0;
volatile uint32_t dma_recovery_count = 0;

static uint32_t first_half_sum = 0;
static uint32_t first_half_valid = 0;

// ==================================================
// ULTRASONIC VARIABLES
// ==================================================

volatile uint32_t rising_edge = 0;
volatile uint32_t falling_edge = 0;

volatile uint32_t echo_duration_us = 0;
volatile uint32_t distance_cm = 0;
volatile uint32_t echo_valid = 0;

volatile uint32_t trigger_count = 0;
volatile uint32_t echo_count = 0;
volatile uint32_t timeout_count = 0;
volatile uint32_t capture_error_count = 0;

volatile uint32_t ultrasonic_fault = 0;
volatile uint32_t ultrasonic_recovery_count = 0;

static volatile uint32_t capture_active = 0;
static volatile uint32_t rising_received = 0;
static volatile uint32_t echo_complete = 0;

// ==================================================
// OLED VARIABLES
// ==================================================

static uint8_t framebuffer[1024];

volatile uint32_t oled_initialized = 0;
volatile uint32_t display_updated = 0;
volatile uint32_t frame_count = 0;
volatile uint32_t bytes_sent = 0;

volatile uint32_t oled_fault = 0;
volatile uint32_t nack_count = 0;
volatile uint32_t i2c_timeout_count = 0;
volatile uint32_t i2c_error_count = 0;
volatile uint32_t i2c_recovery_count = 0;

// ==================================================
// UART VARIABLES
// ==================================================

static volatile uint8_t uart_tx_buffer[UART_TX_SIZE];

volatile uint32_t uart_head = 0;
volatile uint32_t uart_tail = 0;

volatile uint32_t uart_tx_count = 0;
volatile uint32_t uart_irq_count = 0;
volatile uint32_t uart_overflow_count = 0;

volatile uint32_t uart_initialized = 0;
volatile uint32_t uart_packets_sent = 0;

// ==================================================
// SPI VARIABLES
// ==================================================

volatile uint32_t spi_packets_sent = 0;
volatile uint32_t spi_packets_verified = 0;

volatile uint32_t spi_crc_error_count = 0;
volatile uint32_t spi_mismatch_count = 0;
volatile uint32_t spi_timeout_count = 0;

volatile uint32_t spi_fault = 0;
volatile uint32_t spi_recovery_count = 0;

volatile uint32_t spi_self_test_passed = 0;

volatile uint8_t spi_last_tx[SPI_PACKET_SIZE];
volatile uint8_t spi_last_rx[SPI_PACKET_SIZE];

// ==================================================
// VISUAL ALARM VARIABLES
// ==================================================

volatile uint32_t alarm_status = 4;
volatile uint32_t alarm_acknowledged = 0;
volatile uint32_t alarm_task_count = 0;

static TickType_t alarm_ack_tick = 0;

volatile uint32_t interrupt_count = 0;
volatile uint32_t button_press_count = 0;

// ==================================================
// TASK DIAGNOSTICS
// ==================================================

volatile uint32_t sensor_packets = 0;
volatile uint32_t display_packets = 0;
volatile uint32_t telemetry_packets = 0;

volatile uint32_t received_pedal = 0;
volatile uint32_t received_distance = 0;
volatile uint32_t parking_status = 0;

volatile uint32_t display_alarm_state = 0;
volatile uint32_t telemetry_alarm_state = 0;

volatile uint32_t system_error = 0;

// ==================================================
// MEMORY DIAGNOSTICS
// ==================================================

volatile uint32_t free_heap = 0;
volatile uint32_t minimum_free_heap = 0;
volatile uint32_t minimum_stack_bytes = 0;

volatile uint32_t sensor_stack_bytes = 0;
volatile uint32_t display_stack_bytes = 0;
volatile uint32_t telemetry_stack_bytes = 0;
volatile uint32_t button_stack_bytes = 0;
volatile uint32_t alarm_stack_bytes = 0;

volatile uint32_t stack_overflow_count = 0;
volatile uint32_t malloc_failed_count = 0;

volatile uint32_t memory_monitor_count = 0;

// ==================================================
// PERFORMANCE DIAGNOSTICS
// ==================================================

volatile uint32_t sensor_exec_us = 0;
volatile uint32_t display_exec_us = 0;
volatile uint32_t telemetry_exec_us = 0;
volatile uint32_t button_exec_us = 0;
volatile uint32_t alarm_exec_us = 0;

volatile uint32_t sensor_max_exec_us = 0;
volatile uint32_t display_max_exec_us = 0;
volatile uint32_t telemetry_max_exec_us = 0;
volatile uint32_t button_max_exec_us = 0;
volatile uint32_t alarm_max_exec_us = 0;

volatile uint32_t cpu_usage_percent = 0;
volatile uint32_t cpu_usage_max_percent = 0;
volatile uint32_t cpu_stats_valid = 0;

volatile uint32_t dwt_available = 0;

static uint32_t previous_runtime = 0;
static uint32_t previous_idle_runtime = 0;
static uint32_t runtime_sample_valid = 0;

static uint32_t previous_task_runtime[TASK_COUNT];
static uint32_t previous_task_count[TASK_COUNT];

volatile uint32_t task_runtime_sample_valid = 0;

// ==================================================
// STABILITY DIAGNOSTICS
// ==================================================

volatile uint32_t uptime_seconds = 0;
volatile uint32_t uptime_minutes = 0;

volatile uint32_t health_check_count = 0;
volatile uint32_t system_healthy = 0;

volatile uint32_t sensor_stall_count = 0;
volatile uint32_t display_stall_count = 0;
volatile uint32_t telemetry_stall_count = 0;

volatile uint32_t health_fault_mask = 0;

static uint32_t previous_sensor_packets = 0;
static uint32_t previous_display_packets = 0;
static uint32_t previous_telemetry_packets = 0;

// ==================================================
// MANUAL FAULT INJECTION
//
// Change these using the debugger:
// 0 = normal operation
// 1 = inject fault once
// ==================================================

volatile uint32_t inject_dma_fault = 0;
volatile uint32_t inject_ultrasonic_fault = 0;
volatile uint32_t inject_spi_crc_fault = 0;

volatile uint32_t dma_injection_count = 0;
volatile uint32_t ultrasonic_injection_count = 0;
volatile uint32_t spi_injection_count = 0;

// ==================================================
// ERROR RECORDING
// ==================================================

void RecordError(void)
{
    taskENTER_CRITICAL();

    system_error++;

    taskEXIT_CRITICAL();
}

// ==================================================
// MEMORY FAILURE HOOKS
// ==================================================

void vApplicationStackOverflowHook(
    TaskHandle_t xTask,
    char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;

    __disable_irq();

    stack_overflow_count++;
    system_error++;
    system_healthy = 0U;

    while (1)
    {
        __NOP();
    }
}

void vApplicationMallocFailedHook(void)
{
    __disable_irq();

    malloc_failed_count++;
    system_error++;
    system_healthy = 0U;

    while (1)
    {
        __NOP();
    }
}

// ==================================================
// DWT CYCLE COUNTER
// ==================================================

void DWT_Init(void)
{
    CoreDebug->DEMCR |=
        CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0;

    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    uint32_t start = DWT->CYCCNT;

    for (volatile uint32_t i = 0;
         i < 100U;
         i++)
    {
        __NOP();
    }

    dwt_available =
        (DWT->CYCCNT != start);
}

// ==================================================
// SHORT ELAPSED TIME MEASUREMENT
// ==================================================

uint32_t Performance_Start(void)
{
    return DWT->CYCCNT;
}

void Performance_End(
    uint32_t start,
    volatile uint32_t *current,
    volatile uint32_t *maximum)
{
    if (!dwt_available)
        return;

    uint32_t elapsed =
        (DWT->CYCCNT - start) / CPU_MHZ;

    *current = elapsed;

    if (elapsed > *maximum)
    {
        *maximum = elapsed;
    }
}

// ==================================================
// FREERTOS RUNTIME COUNTER
//
// TIM5 already runs at 1 MHz.
// Divide by 16 for a 62500 Hz statistics clock.
//
// Extend TIM5 across hardware counter rollover.
// ==================================================

void RuntimeStats_Init(void)
{
    // TIM5 is initialized before scheduler startup.
}

uint32_t RuntimeStats_GetCounter(void)
{
    static uint32_t last_counter = 0;
    static uint64_t extended_counter = 0;

    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    uint32_t now = TIM5->CNT;

    extended_counter +=
        (uint32_t)(now - last_counter);

    last_counter = now;

    uint32_t result =
        (uint32_t)(extended_counter >> 4);

    __set_PRIMASK(primask);

    return result;
}

// ==================================================
// CPU UTILIZATION
// ==================================================

void CPU_Monitor(void)
{
    TaskStatus_t taskStatus[8];

    uint32_t totalRuntime = 0;

    UBaseType_t count =
        uxTaskGetSystemState(
            taskStatus,
            8U,
            &totalRuntime
        );

    if (count == 0U)
    {
        cpu_stats_valid = 0U;
        return;
    }

    TaskHandle_t idleHandle =
        xTaskGetIdleTaskHandle();

    uint32_t idleRuntime = 0;
    uint32_t idleFound = 0;

    for (UBaseType_t i = 0;
         i < count;
         i++)
    {
        if (taskStatus[i].xHandle ==
            idleHandle)
        {
            idleRuntime =
                taskStatus[i].ulRunTimeCounter;

            idleFound = 1U;
            break;
        }
    }

    if (!idleFound)
    {
        cpu_stats_valid = 0U;
        return;
    }

    if (runtime_sample_valid)
    {
        uint32_t totalDelta =
            totalRuntime - previous_runtime;

        uint32_t idleDelta =
            idleRuntime - previous_idle_runtime;

        if (totalDelta > 0U &&
            idleDelta <= totalDelta)
        {
            uint32_t busyDelta =
                totalDelta - idleDelta;

            cpu_usage_percent =
                (uint32_t)(
                    ((uint64_t)busyDelta * 100U)
                    / totalDelta
                );

            if (cpu_usage_percent >
                cpu_usage_max_percent)
            {
                cpu_usage_max_percent =
                    cpu_usage_percent;
            }

            cpu_stats_valid = 1U;
        }
        else
        {
            cpu_stats_valid = 0U;
        }
    }

    previous_runtime = totalRuntime;
    previous_idle_runtime = idleRuntime;

    runtime_sample_valid = 1U;
}

// ==================================================
// MEMORY MONITOR
// ==================================================

void Memory_Monitor(void)
{
    free_heap =
        xPortGetFreeHeapSize();

    minimum_free_heap =
        xPortGetMinimumEverFreeHeapSize();

    sensor_stack_bytes =
        uxTaskGetStackHighWaterMark(
            sensorTaskHandle
        ) * sizeof(StackType_t);

    display_stack_bytes =
        uxTaskGetStackHighWaterMark(
            displayTaskHandle
        ) * sizeof(StackType_t);

    telemetry_stack_bytes =
        uxTaskGetStackHighWaterMark(
            telemetryTaskHandle
        ) * sizeof(StackType_t);

    button_stack_bytes =
        uxTaskGetStackHighWaterMark(
            buttonTaskHandle
        ) * sizeof(StackType_t);

    alarm_stack_bytes =
        uxTaskGetStackHighWaterMark(
            alarmTaskHandle
        ) * sizeof(StackType_t);

    uint32_t minimum = sensor_stack_bytes;

    if (display_stack_bytes < minimum)
        minimum = display_stack_bytes;

    if (telemetry_stack_bytes < minimum)
        minimum = telemetry_stack_bytes;

    if (button_stack_bytes < minimum)
        minimum = button_stack_bytes;

    if (alarm_stack_bytes < minimum)
        minimum = alarm_stack_bytes;

    minimum_stack_bytes = minimum;

    memory_monitor_count++;
}

// ==================================================
// UART2 INITIALIZATION
// PA2 = TX, PA3 = RX
// ==================================================

void UART2_Init(void)
{
    RCC->AHB1ENR |= (1U << 0);
    (void)RCC->AHB1ENR;

    RCC->APB1ENR |= (1U << 17);
    (void)RCC->APB1ENR;

    GPIOA->MODER &=
        ~((3U << 4) | (3U << 6));

    GPIOA->MODER |=
         (2U << 4) | (2U << 6);

    GPIOA->AFR[0] &=
        ~((0xFU << 8) | (0xFU << 12));

    GPIOA->AFR[0] |=
         (7U << 8) | (7U << 12);

    GPIOA->OTYPER &= ~(1U << 2);

    USART2->CR1 = 0;
    USART2->CR2 = 0;
    USART2->CR3 = 0;

    USART2->BRR = 139U;

    USART2->CR1 |= (1U << 3);
    USART2->CR1 |= (1U << 13);

    NVIC_SetPriority(USART2_IRQn, 6U);
    NVIC_ClearPendingIRQ(USART2_IRQn);
    NVIC_EnableIRQ(USART2_IRQn);

    uart_initialized = 1U;
}

// ==================================================
// UART CIRCULAR BUFFER
// ==================================================

uint32_t UART2_WriteString(const char *str)
{
    uint32_t length =
        (uint32_t)strlen(str);

    if (length == 0U)
        return 1U;

    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    uint32_t free_space =
        (uart_tail + UART_TX_SIZE -
         uart_head - 1U) % UART_TX_SIZE;

    if (length > free_space)
    {
        uart_overflow_count++;

        __set_PRIMASK(primask);

        return 0U;
    }

    while (*str != '\0')
    {
        uart_tx_buffer[uart_head] =
            (uint8_t)*str;

        uart_head =
            (uart_head + 1U) % UART_TX_SIZE;

        str++;
    }

    USART2->CR1 |= (1U << 7);

    __set_PRIMASK(primask);

    return 1U;
}

// ==================================================
// UART INTERRUPT
// ==================================================

void USART2_IRQHandler(void)
{
    if ((USART2->SR & (1U << 7)) &&
        (USART2->CR1 & (1U << 7)))
    {
        uart_irq_count++;

        if (uart_head != uart_tail)
        {
            USART2->DR =
                uart_tx_buffer[uart_tail];

            uart_tail =
                (uart_tail + 1U) % UART_TX_SIZE;

            uart_tx_count++;
        }
        else
        {
            USART2->CR1 &= ~(1U << 7);
        }
    }
}

// ==================================================
// TIM2 - ADC TRIGGER
// 100 Hz
// ==================================================

void TIM2_Init(void)
{
    RCC->APB1ENR |= (1U << 0);
    (void)RCC->APB1ENR;

    TIM2->CR1 = 0;

    TIM2->PSC = 15999U;
    TIM2->ARR = 9U;
    TIM2->CNT = 0;

    TIM2->EGR = 1U;
    TIM2->SR = 0;

    TIM2->CR2 = (2U << 4);
}

// ==================================================
// DMA INITIALIZATION
// ==================================================

void DMA_Init(void)
{
    RCC->AHB1ENR |= (1U << 22);
    (void)RCC->AHB1ENR;

    DMA2_Stream0->CR &= ~1U;

    while (DMA2_Stream0->CR & 1U)
    {
    }

    DMA2->LIFCR = 0x3DU;

    DMA2_Stream0->CR = 0;

    DMA2_Stream0->PAR =
        (uint32_t)&ADC1->DR;

    DMA2_Stream0->M0AR =
        (uint32_t)adc_buffer;

    DMA2_Stream0->NDTR = BUFFER_SIZE;

    DMA2_Stream0->CR =
          (1U << 8)
        | (1U << 10)
        | (1U << 11)
        | (1U << 13)
        | (2U << 16)
        | (1U << 1)
        | (1U << 2)
        | (1U << 3)
        | (1U << 4);

    DMA2_Stream0->FCR = 0;

    NVIC_SetPriority(DMA2_Stream0_IRQn, 5U);

    NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);

    NVIC_EnableIRQ(DMA2_Stream0_IRQn);

    DMA2_Stream0->CR |= 1U;
}

// ==================================================
// ADC INITIALIZATION
// PA1 = ADC1_IN1
// ==================================================

void ADC_Init(void)
{
    RCC->AHB1ENR |= (1U << 0);
    (void)RCC->AHB1ENR;

    RCC->APB2ENR |= (1U << 8);
    (void)RCC->APB2ENR;

    GPIOA->MODER |= (3U << 2);

    GPIOA->PUPDR &= ~(3U << 2);

    ADC->CCR &= ~(3U << 16);

    ADC1->CR1 = 0;
    ADC1->CR2 = 0;

    ADC1->SR = 0;

    ADC1->SMPR2 &= ~(7U << 3);
    ADC1->SMPR2 |= (4U << 3);

    ADC1->SQR1 = 0;
    ADC1->SQR3 = 1U;

    ADC1->CR2 =
          (6U << 24)
        | (1U << 28)
        | (1U << 8)
        | (1U << 9)
        | 1U;

    for (volatile uint32_t i = 0;
         i < 1000U;
         i++)
    {
        __NOP();
    }
}

// ==================================================
// DMA FAULT HANDLING
// ==================================================

void DMA_StopOnFault(void)
{
    TIM2->CR1 &= ~1U;

    ADC1->CR2 &= ~(3U << 28);

    DMA2_Stream0->CR &= ~1U;

    DMA2->LIFCR = 0x3DU;

    first_half_valid = 0U;

    dma_error_count++;
    dma_fault = 1U;
}

// ==================================================
// DMA RECOVERY
// ==================================================

void DMA_Recover(void)
{
    TIM2->CR1 &= ~1U;

    NVIC_DisableIRQ(DMA2_Stream0_IRQn);

    ADC1->CR2 = 0;

    DMA2_Stream0->CR &= ~1U;

    while (DMA2_Stream0->CR & 1U)
    {
    }

    DMA2->LIFCR = 0x3DU;

    first_half_sum = 0U;
    first_half_valid = 0U;

    TIM2_Init();

    DMA_Init();

    ADC_Init();

    dma_fault = 0U;

    dma_recovery_count++;

    TIM2->CR1 |= 1U;
}

// ==================================================
// DMA INTERRUPT
// ==================================================

void DMA2_Stream0_IRQHandler(void)
{
    uint32_t flags = DMA2->LISR;

    if (flags & ((1U << 3) | (1U << 2)))
    {
        DMA_StopOnFault();
        return;
    }

    if ((flags & (1U << 4)) &&
        (flags & (1U << 5)))
    {
        DMA_StopOnFault();
        return;
    }

    if (flags & (1U << 4))
    {
        DMA2->LIFCR = (1U << 4);

        first_half_sum = 0U;

        for (uint32_t i = 0;
             i < HALF_SIZE;
             i++)
        {
            first_half_sum += adc_buffer[i];
        }

        first_half_valid = 1U;

        half_transfer_count++;
    }

    if (flags & (1U << 5))
    {
        DMA2->LIFCR = (1U << 5);

        if (!first_half_valid)
        {
            DMA_StopOnFault();
            return;
        }

        uint32_t second_half_sum = 0U;

        for (uint32_t i = HALF_SIZE;
             i < BUFFER_SIZE;
             i++)
        {
            second_half_sum += adc_buffer[i];
        }

        adc_value =
            (first_half_sum + second_half_sum)
            / BUFFER_SIZE;

        pedal_percent =
            (adc_value * 100U) / 4095U;

        first_half_valid = 0U;

        full_transfer_count++;
    }
}

// ==================================================
// ULTRASONIC GPIO
// PA8 = TRIG
// PA0 = ECHO
// ==================================================

void Ultrasonic_GPIO_Init(void)
{
    RCC->AHB1ENR |= (1U << 0);
    (void)RCC->AHB1ENR;

    GPIOA->MODER &= ~(3U << 16);
    GPIOA->MODER |= (1U << 16);

    GPIOA->OTYPER &= ~TRIG_MASK;

    GPIOA->PUPDR &= ~(3U << 16);

    GPIOA->BSRR = (TRIG_MASK << 16);

    GPIOA->MODER &= ~(3U << 0);
    GPIOA->MODER |= (2U << 0);

    GPIOA->PUPDR &= ~(3U << 0);

    GPIOA->AFR[0] &= ~(0xFU << 0);
    GPIOA->AFR[0] |= (2U << 0);
}

// ==================================================
// TIM5 INPUT CAPTURE
// 1 MHz counter
// ==================================================

void TIM5_Init(void)
{
    RCC->APB1ENR |= (1U << 3);
    (void)RCC->APB1ENR;

    TIM5->CR1 = 0;
    TIM5->CCER = 0;
    TIM5->DIER = 0;

    TIM5->PSC = 15U;
    TIM5->ARR = 0xFFFFFFFFU;
    TIM5->CNT = 0;

    TIM5->CCMR1 =
          (1U << 0)
        | (2U << 8);

    TIM5->CCER =
          (1U << 0)
        | (1U << 4)
        | (1U << 5);

    TIM5->EGR = 1U;
    TIM5->SR = 0;

    NVIC_SetPriority(TIM5_IRQn, 5U);

    NVIC_ClearPendingIRQ(TIM5_IRQn);

    NVIC_EnableIRQ(TIM5_IRQn);

    TIM5->CR1 |= 1U;
}

// ==================================================
// MICROSECOND DELAY
// ==================================================

void Delay_us(uint32_t us)
{
    uint32_t start = TIM5->CNT;

    while ((uint32_t)(TIM5->CNT - start) < us)
    {
    }
}

// ==================================================
// ULTRASONIC TRIGGER
// ==================================================

void Ultrasonic_Trigger(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    TIM5->DIER = 0;
    TIM5->SR = 0;

    rising_received = 0U;
    echo_complete = 0U;
    capture_active = 1U;

    TIM5->DIER =
          (1U << 1)
        | (1U << 2);

    GPIOA->BSRR = TRIG_MASK;

    Delay_us(10U);

    GPIOA->BSRR = (TRIG_MASK << 16);

    trigger_count++;

    __set_PRIMASK(primask);
}

// ==================================================
// TIM5 INTERRUPT
// ==================================================

void TIM5_IRQHandler(void)
{
    uint32_t flags = TIM5->SR;

    if (flags & ((1U << 9) | (1U << 10)))
    {
        capture_error_count++;

        capture_active = 0U;

        TIM5->DIER = 0;
        TIM5->SR = 0;

        return;
    }

    if (flags & (1U << 1))
    {
        uint32_t captured = TIM5->CCR1;

        if (capture_active)
        {
            rising_edge = captured;

            rising_received = 1U;
        }
    }

    if (flags & (1U << 2))
    {
        uint32_t captured = TIM5->CCR2;

        if (capture_active &&
            rising_received)
        {
            falling_edge = captured;

            echo_duration_us =
                falling_edge - rising_edge;

            echo_complete = 1U;
            capture_active = 0U;

            TIM5->DIER = 0;
        }
    }
}

// ==================================================
// ULTRASONIC PROCESSING
// ==================================================

void Ultrasonic_Process(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    TIM5->DIER = 0;

    capture_active = 0U;

    uint32_t completed = echo_complete;
    uint32_t duration = echo_duration_us;

    TIM5->SR = 0;

    __set_PRIMASK(primask);

    if (inject_ultrasonic_fault)
    {
        inject_ultrasonic_fault = 0U;

        ultrasonic_injection_count++;

        completed = 0U;
    }

    if (completed &&
        duration >= 116U &&
        duration <= 23500U)
    {
        distance_cm =
            (duration * 343U) / 20000U;

        echo_valid = 1U;

        echo_count++;

        if (ultrasonic_fault)
        {
            ultrasonic_recovery_count++;
        }

        ultrasonic_fault = 0U;
    }
    else
    {
        echo_valid = 0U;

        distance_cm = 0U;

        ultrasonic_fault = 1U;

        if (!completed)
            timeout_count++;

        else
            capture_error_count++;
    }
}

// ==================================================
// PARKING STATUS
// ==================================================

uint32_t Parking_GetStatus(
    uint32_t distance,
    uint32_t valid)
{
    if (!valid)
        return 4U;

    if (distance < 15U)
        return 3U;

    if (distance < 30U)
        return 2U;

    if (distance <= 50U)
        return 1U;

    return 0U;
}

const char *Parking_GetText(uint32_t status)
{
    switch (status)
    {
        case 0: return "SAFE";
        case 1: return "CAUTION";
        case 2: return "WARNING";
        case 3: return "DANGER";

        default: return "SENSOR FAULT";
    }
}

// ==================================================
// I2C1 INITIALIZATION
// PB8 = SCL
// PB9 = SDA
// ==================================================

void I2C1_Init(void)
{
    RCC->AHB1ENR |= (1U << 1);
    (void)RCC->AHB1ENR;

    RCC->APB1ENR |= (1U << 21);
    (void)RCC->APB1ENR;

    GPIOB->MODER &=
        ~((3U << 16) | (3U << 18));

    GPIOB->MODER |=
         (2U << 16) | (2U << 18);

    GPIOB->OTYPER |=
        (1U << 8) | (1U << 9);

    GPIOB->OSPEEDR |=
        (3U << 16) | (3U << 18);

    GPIOB->PUPDR &=
        ~((3U << 16) | (3U << 18));

    GPIOB->PUPDR |=
         (1U << 16) | (1U << 18);

    GPIOB->AFR[1] &=
        ~((0xFU << 0) | (0xFU << 4));

    GPIOB->AFR[1] |=
         (4U << 0) | (4U << 4);

    RCC->APB1RSTR |= (1U << 21);
    RCC->APB1RSTR &= ~(1U << 21);

    I2C1->CR1 = 0;

    I2C1->CR2 = 16U;
    I2C1->CCR = 80U;
    I2C1->TRISE = 17U;

    I2C1->CR1 |= 1U;
}

// ==================================================
// I2C ERROR CHECK
// ==================================================

uint32_t I2C_CheckError(void)
{
    uint32_t sr = I2C1->SR1;

    if (sr & (1U << 10))
    {
        nack_count++;

        I2C1->SR1 &= ~(1U << 10);

        return 1U;
    }

    uint32_t mask =
          (1U << 8)
        | (1U << 9)
        | (1U << 11)
        | (1U << 14);

    if (sr & mask)
    {
        i2c_error_count++;

        I2C1->SR1 &= ~mask;

        return 1U;
    }

    return 0U;
}

// ==================================================
// I2C WAIT FOR FLAG
// ==================================================

uint32_t I2C_WaitFlag(uint32_t flag)
{
    uint32_t start = TIM5->CNT;

    while (1)
    {
        if (I2C_CheckError())
            return 0U;

        if (I2C1->SR1 & flag)
            return 1U;

        if ((uint32_t)(TIM5->CNT - start)
            >= 20000U)
        {
            i2c_timeout_count++;

            return 0U;
        }
    }
}

// ==================================================
// I2C WAIT FOR IDLE
// ==================================================

uint32_t I2C_WaitIdle(void)
{
    uint32_t start = TIM5->CNT;

    while (I2C1->SR2 & (1U << 1))
    {
        if ((uint32_t)(TIM5->CNT - start)
            >= 20000U)
        {
            i2c_timeout_count++;

            return 0U;
        }
    }

    return 1U;
}

// ==================================================
// I2C RECOVERY
// ==================================================

void I2C_Abort(void)
{
    if (I2C1->SR2 & 1U)
    {
        I2C1->CR1 |= (1U << 9);
    }

    (void)I2C_WaitIdle();

    I2C1_Init();

    i2c_recovery_count++;
}

// ==================================================
// I2C WRITE
// ==================================================

uint32_t I2C_Write(
    uint8_t address,
    uint8_t control,
    const uint8_t *data,
    uint32_t length)
{
    if (!I2C_WaitIdle())
        goto fail;

    I2C1->CR1 |= (1U << 8);

    if (!I2C_WaitFlag(1U << 0))
        goto fail;

    I2C1->DR = address << 1;

    if (!I2C_WaitFlag(1U << 1))
        goto fail;

    (void)I2C1->SR1;
    (void)I2C1->SR2;

    if (!I2C_WaitFlag(1U << 7))
        goto fail;

    I2C1->DR = control;

    for (uint32_t i = 0;
         i < length;
         i++)
    {
        if (!I2C_WaitFlag(1U << 7))
            goto fail;

        I2C1->DR = data[i];
    }

    if (!I2C_WaitFlag(1U << 2))
        goto fail;

    I2C1->CR1 |= (1U << 9);

    if (!I2C_WaitIdle())
        goto fail;

    bytes_sent += length + 1U;

    return 1U;

fail:

    I2C_Abort();

    return 0U;
}

// ==================================================
// OLED INITIALIZATION
// ==================================================

uint32_t OLED_Init(void)
{
    static const uint8_t commands[] =
    {
        0xAE,
        0xD5, 0x80,
        0xA8, 0x3F,
        0xD3, 0x00,
        0x40,
        0x8D, 0x14,
        0x20, 0x00,
        0xA1,
        0xC8,
        0xDA, 0x12,
        0x81, 0xCF,
        0xD9, 0xF1,
        0xDB, 0x40,
        0xA4,
        0xA6,
        0x2E,
        0xAF
    };

    oled_initialized = I2C_Write(
        OLED_ADDRESS,
        0x00,
        commands,
        sizeof(commands)
    );

    oled_fault = !oled_initialized;

    return oled_initialized;
}

// ==================================================
// OLED FONT
// ==================================================

static const uint8_t digit_font[10][5] =
{
    {0x3E,0x51,0x49,0x45,0x3E},
    {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},
    {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},
    {0x06,0x49,0x49,0x29,0x1E}
};

static const uint8_t letter_font[26][5] =
{
    {0x7E,0x11,0x11,0x11,0x7E},
    {0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41},
    {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},
    {0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E},
    {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},
    {0x61,0x51,0x49,0x45,0x43}
};

// ==================================================
// OLED DRAW STRING
// ==================================================

void OLED_DrawString(
    uint32_t x,
    uint32_t page,
    const char *text)
{
    static const uint8_t blank[5] =
        {0,0,0,0,0};

    static const uint8_t colon[5] =
        {0,0x36,0x36,0,0};

    static const uint8_t percent[5] =
        {0x23,0x13,0x08,0x64,0x62};

    static const uint8_t dash[5] =
        {0x08,0x08,0x08,0x08,0x08};

    while (*text &&
           x <= 122U &&
           page < 8U)
    {
        char c = *text++;

        const uint8_t *glyph = blank;

        if (c >= '0' && c <= '9')
            glyph = digit_font[c - '0'];

        else if (c >= 'A' && c <= 'Z')
            glyph = letter_font[c - 'A'];

        else if (c == ':')
            glyph = colon;

        else if (c == '%')
            glyph = percent;

        else if (c == '-')
            glyph = dash;

        for (uint32_t i = 0;
             i < 5U;
             i++)
        {
            framebuffer[page * 128U + x + i]
                = glyph[i];
        }

        framebuffer[page * 128U + x + 5U] = 0;

        x += 6U;
    }
}

// ==================================================
// OLED PROGRESS BAR
// ==================================================

void OLED_DrawBar(uint32_t percent)
{
    if (percent > 100U)
        percent = 100U;

    uint32_t fill =
        (percent * 124U) / 100U;

    for (uint32_t x = 0;
         x < 128U;
         x++)
    {
        framebuffer[256U + x] = 0x81;
    }

    framebuffer[256] = 0xFF;
    framebuffer[383] = 0xFF;

    for (uint32_t x = 0;
         x < fill;
         x++)
    {
        framebuffer[258U + x] |= 0x3C;
    }
}

// ==================================================
// OLED UPDATE
// ==================================================

uint32_t OLED_Update(void)
{
    static const uint8_t commands[] =
    {
        0x21, 0x00, 0x7F,
        0x22, 0x00, 0x07
    };

    if (I2C_Write(
            OLED_ADDRESS,
            0x00,
            commands,
            sizeof(commands))
        &&
        I2C_Write(
            OLED_ADDRESS,
            0x40,
            framebuffer,
            sizeof(framebuffer)))
    {
        frame_count++;

        display_updated = 1U;
        oled_fault = 0U;

        return 1U;
    }

    display_updated = 0U;
    oled_fault = 1U;
    oled_initialized = 0U;

    return 0U;
}

// ==================================================
// OLED DASHBOARD
// ==================================================

uint32_t OLED_DrawDashboard(
    const TelemetryData_t *data)
{
    char line[32];

    memset(
        framebuffer,
        0,
        sizeof(framebuffer)
    );

    OLED_DrawString(
        0, 0,
        "AUTOMOTIVE TELEMETRY"
    );

    if (data->adc_fault)
    {
        OLED_DrawString(
            0, 1,
            "PEDAL: ---"
        );
    }
    else
    {
        snprintf(
            line,
            sizeof(line),
            "PEDAL: %lu%%",
            (unsigned long)data->pedal_percent
        );

        OLED_DrawString(0, 1, line);
    }

    OLED_DrawBar(
        data->adc_fault ?
        0U : data->pedal_percent
    );

    if (data->ultrasonic_fault)
    {
        OLED_DrawString(
            0, 3,
            "DISTANCE: ---"
        );
    }
    else
    {
        snprintf(
            line,
            sizeof(line),
            "DISTANCE: %lu CM",
            (unsigned long)data->distance_cm
        );

        OLED_DrawString(0, 3, line);
    }

    snprintf(
        line,
        sizeof(line),
        "STATUS: %s",
        Parking_GetText(data->parking_status)
    );

    OLED_DrawString(0, 4, line);

    OLED_DrawString(
        0, 5,
        data->adc_fault ?
        "DMA: FAULT" : "DMA: OK"
    );

    snprintf(
        line,
        sizeof(line),
        "CPU: %lu%% SPI:%s",
        (unsigned long)cpu_usage_percent,
        spi_fault ? "ERR" : "OK"
    );

    OLED_DrawString(0, 6, line);

    if (data->parking_status == 0U)
    {
        OLED_DrawString(
            0, 7,
            "ALARM: OFF"
        );
    }
    else if (display_alarm_state)
    {
        OLED_DrawString(
            0, 7,
            "ALARM: ACK"
        );
    }
    else
    {
        OLED_DrawString(
            0, 7,
            "ALARM: ACTIVE"
        );
    }

    return OLED_Update();
}

// ==================================================
// SHARED ALARM STATE
// ==================================================

uint32_t Alarm_GetState(
    uint32_t *acknowledged,
    uint32_t *status)
{
    if (xSemaphoreTake(
            alarmMutex,
            pdMS_TO_TICKS(20)) == pdTRUE)
    {
        *acknowledged = alarm_acknowledged;
        *status = alarm_status;

        xSemaphoreGive(alarmMutex);

        return 1U;
    }

    RecordError();

    return 0U;
}

// ==================================================
// PC13 USER BUTTON
// ==================================================

void Button_Init(void)
{
    RCC->AHB1ENR |= (1U << 2);
    (void)RCC->AHB1ENR;

    RCC->APB2ENR |= (1U << 14);
    (void)RCC->APB2ENR;

    GPIOC->MODER &= ~(3U << 26);

    GPIOC->PUPDR &= ~(3U << 26);

    EXTI->IMR &= ~BUTTON_MASK;

    SYSCFG->EXTICR[3] &= ~(0xFU << 4);

    SYSCFG->EXTICR[3] |= (2U << 4);

    EXTI->RTSR |= BUTTON_MASK;

    EXTI->FTSR &= ~BUTTON_MASK;

    EXTI->PR = BUTTON_MASK;

    NVIC_SetPriority(
        EXTI15_10_IRQn,
        6U
    );

    NVIC_ClearPendingIRQ(
        EXTI15_10_IRQn
    );

    NVIC_EnableIRQ(
        EXTI15_10_IRQn
    );
}

// ==================================================
// BUTTON INTERRUPT
// ==================================================

void EXTI15_10_IRQHandler(void)
{
    BaseType_t higherPriorityTaskWoken =
        pdFALSE;

    if (EXTI->PR & BUTTON_MASK)
    {
        EXTI->PR = BUTTON_MASK;

        interrupt_count++;

        xSemaphoreGiveFromISR(
            buttonSemaphore,
            &higherPriorityTaskWoken
        );

        portYIELD_FROM_ISR(
            higherPriorityTaskWoken
        );
    }
}

// ==================================================
// SPI1 INITIALIZATION
// PA5 = SCK
// PA6 = MISO
// PA7 = MOSI
// ==================================================

void SPI1_Init(void)
{
    RCC->AHB1ENR |= (1U << 0);
    (void)RCC->AHB1ENR;

    RCC->APB2ENR |= (1U << 12);
    (void)RCC->APB2ENR;

    GPIOA->MODER &=
        ~((3U << 10) |
          (3U << 12) |
          (3U << 14));

    GPIOA->MODER |=
         (2U << 10) |
         (2U << 12) |
         (2U << 14);

    GPIOA->AFR[0] &=
        ~((0xFU << 20) |
          (0xFU << 24) |
          (0xFU << 28));

    GPIOA->AFR[0] |=
         (5U << 20) |
         (5U << 24) |
         (5U << 28);

    GPIOA->OTYPER &=
        ~((1U << 5) |
          (1U << 6) |
          (1U << 7));

    GPIOA->PUPDR &=
        ~((3U << 10) |
          (3U << 12) |
          (3U << 14));

    GPIOA->PUPDR |= (2U << 12);

    GPIOA->OSPEEDR |=
         (3U << 10) |
         (3U << 12) |
         (3U << 14);

    RCC->APB2RSTR |= (1U << 12);
    RCC->APB2RSTR &= ~(1U << 12);

    SPI1->CR1 = 0;
    SPI1->CR2 = 0;

    SPI1->CR1 |= (1U << 2);

    // 16 MHz / 16 = 1 MHz
    SPI1->CR1 |= (3U << 3);

    SPI1->CR1 |= (1U << 8);
    SPI1->CR1 |= (1U << 9);

    SPI1->CR1 |= (1U << 6);
}

// ==================================================
// SPI TIMEOUT
// ==================================================

static uint32_t SPI_Wait(
    uint32_t mask,
    uint32_t wanted)
{
    uint32_t start = TIM5->CNT;

    while (1)
    {
        uint32_t status = SPI1->SR;

        if (status & ((1U << 5) |
                      (1U << 6)))
        {
            return 0U;
        }

        if ((status & mask) == wanted)
        {
            return 1U;
        }

        if ((uint32_t)(TIM5->CNT - start)
            >= 5000U)
        {
            spi_timeout_count++;

            return 0U;
        }
    }
}

// ==================================================
// SPI TRANSFER
// ==================================================

static uint32_t SPI_Transfer(
    const uint8_t *tx,
    uint8_t *rx)
{
    for (uint32_t i = 0;
         i < SPI_PACKET_SIZE;
         i++)
    {
        if (!SPI_Wait(
                (1U << 1),
                (1U << 1)))
        {
            return 0U;
        }

        *(__IO uint8_t *)&SPI1->DR = tx[i];

        if (!SPI_Wait(
                (1U << 0),
                (1U << 0)))
        {
            return 0U;
        }

        rx[i] =
            *(__IO uint8_t *)&SPI1->DR;
    }

    if (!SPI_Wait(
            (1U << 1),
            (1U << 1)))
    {
        return 0U;
    }

    if (!SPI_Wait((1U << 7), 0U))
    {
        return 0U;
    }

    return 1U;
}

// ==================================================
// CRC16 CCITT-FALSE
// ==================================================

uint16_t CRC16(
    const uint8_t *data,
    uint32_t length)
{
    uint16_t crc = 0xFFFFU;

    for (uint32_t i = 0;
         i < length;
         i++)
    {
        crc ^= (uint16_t)data[i] << 8;

        for (uint32_t bit = 0;
             bit < 8U;
             bit++)
        {
            if (crc & 0x8000U)
            {
                crc = (uint16_t)(
                    (crc << 1) ^ 0x1021U
                );
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

// ==================================================
// SPI CRC VERIFICATION
// ==================================================

static uint32_t SPI_CRCValid(
    const uint8_t *packet)
{
    uint16_t receivedCRC =
        (uint16_t)packet[14] |
        ((uint16_t)packet[15] << 8);

    uint16_t calculatedCRC =
        CRC16(packet, 14U);

    return receivedCRC == calculatedCRC;
}

// ==================================================
// SPI RECOVERY
// ==================================================

static void SPI_Recover(void)
{
    spi_fault = 1U;

    spi_recovery_count++;

    SPI1_Init();

    RecordError();
}

// ==================================================
// SPI TELEMETRY PACKET
// ==================================================

static void SPI_SendTelemetry(
    const TelemetryData_t *data,
    uint32_t acknowledged)
{
    uint8_t tx[SPI_PACKET_SIZE] = {0};
    uint8_t rx[SPI_PACKET_SIZE] = {0};

    tx[0] = 0xAA;
    tx[1] = 0x55;

    tx[2] =
        (uint8_t)data->sequence_number;

    tx[3] =
        (uint8_t)(data->sequence_number >> 8);

    tx[4] =
        (uint8_t)(data->sequence_number >> 16);

    tx[5] =
        (uint8_t)(data->sequence_number >> 24);

    tx[6] =
        (uint8_t)data->adc_value;

    tx[7] =
        (uint8_t)(data->adc_value >> 8);

    tx[8] =
        (uint8_t)data->pedal_percent;

    tx[9] =
        (uint8_t)data->distance_cm;

    tx[10] =
        (uint8_t)(data->distance_cm >> 8);

    tx[11] =
        (uint8_t)data->parking_status;

    tx[12] =
        (uint8_t)acknowledged;

    tx[13] =
          (data->adc_fault ? 1U : 0U)
        | (data->ultrasonic_fault ? 2U : 0U)
        | (oled_fault ? 4U : 0U);

    uint16_t crc = CRC16(tx, 14U);

    tx[14] = (uint8_t)crc;
    tx[15] = (uint8_t)(crc >> 8);

    for (uint32_t i = 0;
         i < SPI_PACKET_SIZE;
         i++)
    {
        spi_last_tx[i] = tx[i];
    }

    if (!SPI_Transfer(tx, rx))
    {
        SPI_Recover();

        return;
    }

    spi_packets_sent++;

    // Controlled software fault injection
    if (inject_spi_crc_fault)
    {
        inject_spi_crc_fault = 0U;

        spi_injection_count++;

        rx[4] ^= 1U;
    }

    for (uint32_t i = 0;
         i < SPI_PACKET_SIZE;
         i++)
    {
        spi_last_rx[i] = rx[i];
    }

    if (!SPI_CRCValid(rx))
    {
        spi_crc_error_count++;

        SPI_Recover();

        return;
    }

    if (memcmp(
            tx,
            rx,
            SPI_PACKET_SIZE) != 0)
    {
        spi_mismatch_count++;

        SPI_Recover();

        return;
    }

    spi_packets_verified++;

    spi_fault = 0U;
}

// ==================================================
// CRC SELF TEST
// ==================================================

static void SPI_SelfTest(void)
{
    uint8_t packet[SPI_PACKET_SIZE] =
    {
        0xAA, 0x55
    };

    uint16_t crc = CRC16(packet, 14U);

    packet[14] = (uint8_t)crc;
    packet[15] = (uint8_t)(crc >> 8);

    uint32_t validPacket =
        SPI_CRCValid(packet);

    packet[4] ^= 1U;

    uint32_t corruptedPacket =
        SPI_CRCValid(packet);

    uint16_t standardCRC =
        CRC16(
            (const uint8_t *)"123456789",
            9U
        );

    if (validPacket &&
        !corruptedPacket &&
        standardCRC == 0x29B1U)
    {
        spi_self_test_passed = 1U;
    }
    else
    {
        spi_self_test_passed = 0U;

        RecordError();
    }
}

// ==================================================
// SYSTEM HEALTH MONITOR
// ==================================================

void Health_Monitor(void)
{
    static uint32_t initialized = 0U;

    static TickType_t previous_tick = 0U;

    static uint32_t remaining_ticks = 0U;

    TickType_t now =
        xTaskGetTickCount();

    uint32_t elapsed =
        (uint32_t)(now - previous_tick);

    previous_tick = now;

    uint64_t accumulated =
        (uint64_t)remaining_ticks + elapsed;

    uptime_seconds +=
        (uint32_t)(
            accumulated / configTICK_RATE_HZ
        );

    remaining_ticks =
        (uint32_t)(
            accumulated % configTICK_RATE_HZ
        );

    uptime_minutes =
        uptime_seconds / 60U;

    uint32_t mask = 0U;

    if (dma_fault)
        mask |= (1U << 0);

    if (ultrasonic_fault)
        mask |= (1U << 1);

    if (oled_fault || !oled_initialized)
        mask |= (1U << 2);

    if (spi_fault || !spi_self_test_passed)
        mask |= (1U << 3);

    if (stack_overflow_count ||
        malloc_failed_count ||
        minimum_stack_bytes < 128U ||
        free_heap < 1024U)
    {
        mask |= (1U << 4);
    }

    if (initialized)
    {
        if (sensor_packets ==
            previous_sensor_packets)
        {
            sensor_stall_count++;

            mask |= (1U << 5);
        }

        if (display_packets ==
            previous_display_packets)
        {
            display_stall_count++;

            mask |= (1U << 6);
        }

        if (telemetry_packets ==
            previous_telemetry_packets)
        {
            telemetry_stall_count++;

            mask |= (1U << 7);
        }
    }

    previous_sensor_packets =
        sensor_packets;

    previous_display_packets =
        display_packets;

    previous_telemetry_packets =
        telemetry_packets;

    health_fault_mask = mask;

    system_healthy = (mask == 0U);

    health_check_count++;

    initialized = 1U;
}

// ==================================================
// TASK 1 - SENSOR
// Priority 3
// Period 100 ms
// ==================================================

void SensorTask(void *pvParameters)
{
    (void)pvParameters;

    TelemetryData_t data = {0};

    uint32_t previous_dma_count = 0;

    TIM2->CR1 |= 1U;

    vTaskDelay(pdMS_TO_TICKS(100));

    TickType_t lastWakeTime =
        xTaskGetTickCount();

    while (1)
    {
        // Controlled DMA fault injection
        if (inject_dma_fault)
        {
            inject_dma_fault = 0U;

            dma_injection_count++;

            uint32_t primask =
                __get_PRIMASK();

            __disable_irq();

            DMA_StopOnFault();

            __set_PRIMASK(primask);
        }

        // Detect ADC overrun
        if (ADC1->SR & (1U << 5))
        {
            uint32_t primask =
                __get_PRIMASK();

            __disable_irq();

            DMA_StopOnFault();

            __set_PRIMASK(primask);
        }

        Ultrasonic_Trigger();

        // Wait for echo without occupying CPU
        vTaskDelay(pdMS_TO_TICKS(40));

        uint32_t start =
            Performance_Start();

        Ultrasonic_Process();

        uint32_t primask =
            __get_PRIMASK();

        __disable_irq();

        data.adc_value = adc_value;

        data.pedal_percent =
            (data.adc_value * 100U) / 4095U;

        uint32_t dma_count =
            full_transfer_count;

        data.adc_fault =
            dma_fault ||
            (dma_count == previous_dma_count);

        previous_dma_count = dma_count;

        __set_PRIMASK(primask);

        data.distance_cm =
            distance_cm;

        data.ultrasonic_fault =
            !echo_valid;

        data.parking_status =
            Parking_GetStatus(
                distance_cm,
                echo_valid
            );

        parking_status =
            data.parking_status;

        data.sequence_number++;

        BaseType_t displayResult =
            xQueueOverwrite(
                displayQueue,
                &data
            );

        BaseType_t telemetryResult =
            xQueueOverwrite(
                telemetryQueue,
                &data
            );

        BaseType_t alarmResult =
            xQueueOverwrite(
                alarmQueue,
                &data
            );

        if (displayResult == pdPASS &&
            telemetryResult == pdPASS &&
            alarmResult == pdPASS)
        {
            sensor_packets++;
        }
        else
        {
            RecordError();
        }

        // Recover after publishing fault
        if (data.adc_fault)
        {
            RecordError();

            DMA_Recover();
        }

        Performance_End(
            start,
            &sensor_exec_us,
            &sensor_max_exec_us
        );

        vTaskDelayUntil(
            &lastWakeTime,
            pdMS_TO_TICKS(100)
        );
    }
}

// ==================================================
// TASK 2 - DISPLAY
// Priority 1
// Period 500 ms
// ==================================================

void DisplayTask(void *pvParameters)
{
    (void)pvParameters;

    TelemetryData_t data;

    uint32_t alarmState = 0U;
    uint32_t currentStatus = 4U;

    vTaskDelay(pdMS_TO_TICKS(200));

    OLED_Init();

    TickType_t lastWakeTime =
        xTaskGetTickCount();

    while (1)
    {
        if (xQueueReceive(
                displayQueue,
                &data,
                pdMS_TO_TICKS(20)) == pdPASS)
        {
            uint32_t start =
                Performance_Start();

            received_pedal =
                data.pedal_percent;

            received_distance =
                data.distance_cm;

            if (Alarm_GetState(
                    &alarmState,
                    &currentStatus))
            {
                display_alarm_state =
                    alarmState;

                if (currentStatus == 4U)
                {
                    data.parking_status = 4U;
                    data.ultrasonic_fault = 1U;
                }
            }

            if (!oled_initialized)
            {
                OLED_Init();
            }

            if (oled_initialized)
            {
                if (OLED_DrawDashboard(&data))
                {
                    display_packets++;
                }
                else
                {
                    RecordError();
                }
            }

            Performance_End(
                start,
                &display_exec_us,
                &display_max_exec_us
            );
        }
        else
        {
            RecordError();

            // Do not retain a stale valid display
            data.adc_fault = 1U;
            data.ultrasonic_fault = 1U;
            data.parking_status = 4U;

            display_alarm_state = 0U;

            if (!oled_initialized)
                OLED_Init();

            if (oled_initialized)
                OLED_DrawDashboard(&data);
        }

        vTaskDelayUntil(
            &lastWakeTime,
            pdMS_TO_TICKS(500)
        );
    }
}

// ==================================================
// TASK 3 - TELEMETRY
// Priority 2
// Period 1000 ms
// ==================================================

void TelemetryTask(void *pvParameters)
{
    (void)pvParameters;

    TelemetryData_t data;

    uint32_t alarmState = 0U;
    uint32_t currentStatus = 4U;

    char message[480];

    char adcText[16];
    char pedalText[16];
    char distanceText[16];

    vTaskDelay(pdMS_TO_TICKS(200));

    SPI_SelfTest();

    UART2_WriteString(
        "\r\n"
        "AUTOMOTIVE TELEMETRY LOGGER\r\n"
        "FINAL FIRMWARE\r\n"
        "STM32F446RE + FREERTOS\r\n"
        "VISUAL WARNING SYSTEM\r\n"
        "--------------------------------\r\n"
    );

    vTaskDelay(pdMS_TO_TICKS(100));

    TickType_t lastWakeTime =
        xTaskGetTickCount();

    while (1)
    {
        if (xQueueReceive(
                telemetryQueue,
                &data,
                pdMS_TO_TICKS(20)) == pdPASS)
        {
            uint32_t start =
                Performance_Start();

            if (Alarm_GetState(
                    &alarmState,
                    &currentStatus))
            {
                telemetry_alarm_state =
                    alarmState;

                if (currentStatus == 4U)
                {
                    data.parking_status = 4U;
                    data.ultrasonic_fault = 1U;
                }

                SPI_SendTelemetry(
                    &data,
                    alarmState
                );

                const char *alarmText;

                if (data.parking_status == 0U)
                    alarmText = "OFF";

                else if (alarmState)
                    alarmText = "ACK";

                else
                    alarmText = "ACTIVE";

                if (data.adc_fault)
                {
                    strcpy(adcText, "---");

                    strcpy(pedalText, "---");
                }
                else
                {
                    snprintf(
                        adcText,
                        sizeof(adcText),
                        "%lu",
                        (unsigned long)data.adc_value
                    );

                    snprintf(
                        pedalText,
                        sizeof(pedalText),
                        "%lu%%",
                        (unsigned long)data.pedal_percent
                    );
                }

                if (data.ultrasonic_fault)
                {
                    strcpy(distanceText, "---");
                }
                else
                {
                    snprintf(
                        distanceText,
                        sizeof(distanceText),
                        "%lu cm",
                        (unsigned long)data.distance_cm
                    );
                }

                Memory_Monitor();

                CPU_Monitor();

                int length = snprintf(
                    message,
                    sizeof(message),

                    "SEQ:%lu ADC:%s PEDAL:%s\r\n"
                    "DIST:%s STATUS:%s\r\n"
                    "ALARM:%s DMA:%s OLED:%s SPI:%s\r\n"
                    "CPU:%lu%% HEAP:%lu MINHEAP:%lu\r\n"
                    "STACK FREE:%lu UPTIME:%lu SEC\r\n"
                    "SPI TX:%lu VERIFIED:%lu CRCERR:%lu\r\n"
                    "ERRORS:%lu HEALTH:%s\r\n"
                    "--------------------------------\r\n",

                    (unsigned long)data.sequence_number,

                    adcText,
                    pedalText,
                    distanceText,

                    Parking_GetText(
                        data.parking_status
                    ),

                    alarmText,

                    data.adc_fault ?
                    "FAULT" : "OK",

                    oled_fault ?
                    "FAULT" : "OK",

                    spi_fault ?
                    "FAULT" : "OK",

                    (unsigned long)cpu_usage_percent,

                    (unsigned long)free_heap,

                    (unsigned long)minimum_free_heap,

                    (unsigned long)minimum_stack_bytes,

                    (unsigned long)uptime_seconds,

                    (unsigned long)spi_packets_sent,

                    (unsigned long)spi_packets_verified,

                    (unsigned long)spi_crc_error_count,

                    (unsigned long)system_error,

                    system_healthy ?
                    "OK" : "CHECK"
                );

                if (length >= 0 &&
                    (size_t)length < sizeof(message) &&
                    UART2_WriteString(message))
                {
                    uart_packets_sent++;

                    telemetry_packets++;
                }
                else
                {
                    RecordError();
                }
            }

            Performance_End(
                start,
                &telemetry_exec_us,
                &telemetry_max_exec_us
            );
        }
        else
        {
            RecordError();
        }

        Health_Monitor();

        vTaskDelayUntil(
            &lastWakeTime,
            pdMS_TO_TICKS(1000)
        );
    }
}

// ==================================================
// TASK 4 - BUTTON
// Priority 3
// Interrupt driven
// ==================================================

void ButtonTask(void *pvParameters)
{
    (void)pvParameters;

    EXTI->PR = BUTTON_MASK;

    EXTI->IMR |= BUTTON_MASK;

    while (1)
    {
        if (xSemaphoreTake(
                buttonSemaphore,
                portMAX_DELAY) == pdTRUE)
        {
            vTaskDelay(pdMS_TO_TICKS(30));

            if (GPIOC->IDR & BUTTON_MASK)
            {
                uint32_t start =
                    Performance_Start();

                button_press_count++;

                if (xSemaphoreTake(
                        alarmMutex,
                        pdMS_TO_TICKS(20))
                        == pdTRUE)
                {
                    if (alarm_status != 0U)
                    {
                        alarm_acknowledged ^= 1U;

                        alarm_ack_tick =
                            xTaskGetTickCount();
                    }
                    else
                    {
                        alarm_acknowledged = 0U;
                    }

                    xSemaphoreGive(alarmMutex);
                }
                else
                {
                    RecordError();
                }

                Performance_End(
                    start,
                    &button_exec_us,
                    &button_max_exec_us
                );

                while (GPIOC->IDR &
                       BUTTON_MASK)
                {
                    vTaskDelay(
                        pdMS_TO_TICKS(10)
                    );
                }

                vTaskDelay(
                    pdMS_TO_TICKS(30)
                );
            }

            xSemaphoreTake(
                buttonSemaphore,
                0U
            );
        }
    }
}

// ==================================================
// TASK 5 - VISUAL ALARM
// Priority 3
// Period 20 ms
// ==================================================

void AlarmTask(void *pvParameters)
{
    (void)pvParameters;

    TelemetryData_t data;

    uint32_t status = 4U;
    uint32_t previousStatus = 4U;

    TickType_t lastSensorTick =
        xTaskGetTickCount();

    TickType_t lastWakeTime =
        xTaskGetTickCount();

    while (1)
    {
        uint32_t start =
            Performance_Start();

        if (xQueueReceive(
                alarmQueue,
                &data,
                0U) == pdPASS)
        {
            status = data.parking_status;

            lastSensorTick =
                xTaskGetTickCount();
        }

        TickType_t now =
            xTaskGetTickCount();

        // Detect stale sensor data
        if ((TickType_t)(now - lastSensorTick)
            >= pdMS_TO_TICKS(300))
        {
            status = 4U;
        }

        if (xSemaphoreTake(
                alarmMutex,
                pdMS_TO_TICKS(20)) == pdTRUE)
        {
            now = xTaskGetTickCount();

            if (status != previousStatus)
            {
                alarm_acknowledged = 0U;

                previousStatus = status;
            }

            if (status == 0U)
            {
                alarm_acknowledged = 0U;
            }

            if (alarm_acknowledged &&
                (TickType_t)(now - alarm_ack_tick)
                >= pdMS_TO_TICKS(ALARM_ACK_MS))
            {
                alarm_acknowledged = 0U;
            }

            alarm_status = status;

            xSemaphoreGive(alarmMutex);
        }
        else
        {
            RecordError();
        }

        alarm_task_count++;

        Performance_End(
            start,
            &alarm_exec_us,
            &alarm_max_exec_us
        );

        vTaskDelayUntil(
            &lastWakeTime,
            pdMS_TO_TICKS(20)
        );
    }
}

// ==================================================
// MAIN PROGRAM
// ==================================================

int main(void)
{
    // Enable Cortex-M4 hardware FPU
    SCB->CPACR |= (0xFU << 20);

    __DSB();
    __ISB();

    NVIC_SetPriorityGrouping(0U);

    // Initialize performance counter
    DWT_Init();

    // Initialize register-level peripherals
    TIM2_Init();

    DMA_Init();

    ADC_Init();

    Ultrasonic_GPIO_Init();

    TIM5_Init();

    I2C1_Init();

    UART2_Init();

    SPI1_Init();

    Button_Init();

    // Create queues
    displayQueue = xQueueCreate(
        1,
        sizeof(TelemetryData_t)
    );

    telemetryQueue = xQueueCreate(
        1,
        sizeof(TelemetryData_t)
    );

    alarmQueue = xQueueCreate(
        1,
        sizeof(TelemetryData_t)
    );

    // Create synchronization objects
    buttonSemaphore =
        xSemaphoreCreateBinary();

    alarmMutex =
        xSemaphoreCreateMutex();

    if (displayQueue == NULL ||
        telemetryQueue == NULL ||
        alarmQueue == NULL ||
        buttonSemaphore == NULL ||
        alarmMutex == NULL)
    {
        system_error++;

        while (1)
        {
            __NOP();
        }
    }

    // Sensor task
    BaseType_t sensorResult = xTaskCreate(
        SensorTask,
        "Sensor",
        256,
        NULL,
        3,
        &sensorTaskHandle
    );

    // Display task
    BaseType_t displayResult = xTaskCreate(
        DisplayTask,
        "Display",
        512,
        NULL,
        1,
        &displayTaskHandle
    );

    // Telemetry task
    // Increased stack for final diagnostics
    BaseType_t telemetryResult = xTaskCreate(
        TelemetryTask,
        "Telemetry",
        768,
        NULL,
        2,
        &telemetryTaskHandle
    );

    // Button task
    BaseType_t buttonResult = xTaskCreate(
        ButtonTask,
        "Button",
        256,
        NULL,
        3,
        &buttonTaskHandle
    );

    // Visual alarm task
    BaseType_t alarmResult = xTaskCreate(
        AlarmTask,
        "Alarm",
        256,
        NULL,
        3,
        &alarmTaskHandle
    );

    if (sensorResult == pdPASS &&
        displayResult == pdPASS &&
        telemetryResult == pdPASS &&
        buttonResult == pdPASS &&
        alarmResult == pdPASS)
    {
        vTaskStartScheduler();
    }

    system_error++;

    while (1)
    {
        __NOP();
    }
}
