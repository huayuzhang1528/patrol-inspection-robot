/* STM32F767ZI sensor node: board setup. The work is done in node.c. */
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "node.h"
#include "sht3x.h"
#include "stm32f7xx_hal.h"
#include "task.h"

#define SHT31_ADDRESS 0x45
#define LED_GREEN GPIO_PIN_0
#define LED_BLUE GPIO_PIN_7
#define LED_RED GPIO_PIN_14

static I2C_HandleTypeDef i2c;
static UART_HandleTypeDef uart; /* USB serial port of the ST-LINK */

void fatal_error(const char *where, int line)
{
    char text[128];
    __disable_irq();
    HAL_GPIO_WritePin(GPIOB, LED_RED, GPIO_PIN_SET);
    int n = snprintf(text, sizeof text, "stopped: %s, line %d\r\n", where, line);
    for (int i = 0; i < n && i < (int)sizeof text - 1; i++) {
        while (!(uart.Instance->ISR & USART_ISR_TXE)) {
        }
        uart.Instance->TDR = (uint8_t)text[i];
    }
    for (;;) {
    }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    fatal_error(name, 0);
}

void vApplicationMallocFailedHook(void)
{
    fatal_error("out of FreeRTOS heap", 0);
}

static void check(HAL_StatusTypeDef status, const char *what)
{
    if (status != HAL_OK)
        fatal_error(what, 0);
}

/* -- interrupts ------------------------------------------------------------------------ */

void xPortSysTickHandler(void);

/* One 1 ms tick for both the HAL and FreeRTOS. */
void SysTick_Handler(void)
{
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
        xPortSysTickHandler();
}

void HardFault_Handler(void)
{
    fatal_error("hard fault", 0);
}

/* -- board ----------------------------------------------------------------------------- */

/* RAM is made non-cacheable, so that the Ethernet DMA and the CPU always see the same data.
 * Code and constants in flash are cached. */
static void mpu_setup(void)
{
    MPU_Region_InitTypeDef region = {.Enable = MPU_REGION_ENABLE,
                                     .Number = MPU_REGION_NUMBER0,
                                     .BaseAddress = 0x20000000,
                                     .Size = MPU_REGION_SIZE_512KB,
                                     .AccessPermission = MPU_REGION_FULL_ACCESS,
                                     .TypeExtField = MPU_TEX_LEVEL1,
                                     .IsCacheable = MPU_ACCESS_NOT_CACHEABLE,
                                     .IsBufferable = MPU_ACCESS_NOT_BUFFERABLE,
                                     .IsShareable = MPU_ACCESS_SHAREABLE,
                                     .DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE};
    HAL_MPU_Disable();
    HAL_MPU_ConfigRegion(&region);
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
    SCB_EnableICache();
    SCB_EnableDCache();
}

/* 216 MHz from the 8 MHz clock that the ST-LINK supplies. */
static void clock_setup(void)
{
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    RCC_OscInitTypeDef oscillator = {.OscillatorType = RCC_OSCILLATORTYPE_HSE,
                                     .HSEState = RCC_HSE_BYPASS,
                                     .PLL = {.PLLState = RCC_PLL_ON,
                                             .PLLSource = RCC_PLLSOURCE_HSE,
                                             .PLLM = 8,
                                             .PLLN = 432,
                                             .PLLP = RCC_PLLP_DIV2,
                                             .PLLQ = 9,
                                             .PLLR = 7}};
    check(HAL_RCC_OscConfig(&oscillator), "oscillator");
    check(HAL_PWREx_EnableOverDrive(), "overdrive");
    RCC_ClkInitTypeDef clocks = {.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK
                                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2,
                                 .SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK,
                                 .AHBCLKDivider = RCC_SYSCLK_DIV1,
                                 .APB1CLKDivider = RCC_HCLK_DIV4,
                                 .APB2CLKDivider = RCC_HCLK_DIV2};
    check(HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_7), "clocks");
}

static void pins_setup(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitTypeDef pins = {.Pin = LED_GREEN | LED_BLUE | LED_RED, .Mode = GPIO_MODE_OUTPUT_PP};
    HAL_GPIO_Init(GPIOB, &pins);
    pins = (GPIO_InitTypeDef){.Pin = GPIO_PIN_8 | GPIO_PIN_9, /* SCL, SDA */
                              .Mode = GPIO_MODE_AF_OD,
                              .Pull = GPIO_PULLUP,
                              .Speed = GPIO_SPEED_FREQ_VERY_HIGH,
                              .Alternate = GPIO_AF4_I2C1};
    HAL_GPIO_Init(GPIOB, &pins);
    pins = (GPIO_InitTypeDef){.Pin = GPIO_PIN_8 | GPIO_PIN_9, /* TX, RX to the ST-LINK */
                              .Mode = GPIO_MODE_AF_PP,
                              .Speed = GPIO_SPEED_FREQ_HIGH,
                              .Alternate = GPIO_AF7_USART3};
    HAL_GPIO_Init(GPIOD, &pins);
}

static void uart_setup(void)
{
    __HAL_RCC_USART3_CLK_ENABLE();
    uart.Instance = USART3;
    uart.Init.BaudRate = 115200;
    uart.Init.WordLength = UART_WORDLENGTH_8B;
    uart.Init.StopBits = UART_STOPBITS_1;
    uart.Init.Mode = UART_MODE_TX_RX;
    check(HAL_UART_Init(&uart), "serial port");
}

static void i2c_setup(void)
{
    __HAL_RCC_I2C1_CONFIG(RCC_I2C1CLKSOURCE_HSI); /* 16 MHz */
    __HAL_RCC_HSI_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    i2c.Instance = I2C1;
    i2c.Init.Timing = 0x30420F13; /* 100 kHz at 16 MHz, from the reference manual */
    i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    check(HAL_I2C_Init(&i2c), "I2C");
}

bool board_read_sensor(int32_t *temperature_centi, uint32_t *humidity_centi)
{
    return sht3x_one_shot_measurement_clock_stretching(
        &i2c, SHT31_ADDRESS, SHT3X_CLOCK_STRETCH_HIGH, temperature_centi, humidity_centi);
}

void board_show(bool synced, bool message_sent)
{
    HAL_GPIO_WritePin(GPIOB, LED_GREEN, synced ? GPIO_PIN_SET : GPIO_PIN_RESET);
    if (message_sent)
        HAL_GPIO_TogglePin(GPIOB, LED_BLUE);
}

/* Different at every start: the chip's true random number generator. */
static uint32_t random_number(void)
{
    __HAL_RCC_RNG_CLK_ENABLE();
    RNG->CR |= RNG_CR_RNGEN;
    for (uint32_t start = HAL_GetTick(); HAL_GetTick() - start < 100;)
        if (RNG->SR & RNG_SR_DRDY)
            return RNG->DR;
    return HAL_GetUIDw0() ^ SysTick->VAL;
}

int main(void)
{
    mpu_setup();
    HAL_Init();
    clock_setup();
    pins_setup();
    uart_setup();
    i2c_setup();
    static const char hello[] = "sensor node started\r\n";
    HAL_UART_Transmit(&uart, (const uint8_t *)hello, sizeof hello - 1, 100);
    node_start(random_number());
    vTaskStartScheduler();
    fatal_error("scheduler", 0);
}
