#include "ptp_clock.h"

#include "FreeRTOS.h"
#include "stm32f7xx_hal.h"
#include "task.h"

#define NS_PER_S 1000000000LL

/* Every HCLK cycle `addend` is added to a 32-bit accumulator, and every time that overflows the
 * clock moves on by INCREMENT_NS. With 10 ns it has to overflow 100 million times a second:
 * addend = 2^32 * 100 MHz / HCLK. A slightly different addend changes the speed of the clock,
 * at 216 MHz in steps of 0.5 ppb. */
#define INCREMENT_NS 10u
#define OVERFLOWS_PER_S (NS_PER_S / INCREMENT_NS)

/* Bit 31 of the update register: subtract instead of add. */
#define SUBTRACT 0x80000000u

static uint32_t nominal_addend;

static void command(uint32_t bit)
{
    ETH->PTPTSCR |= bit;
    while (ETH->PTPTSCR & bit) { /* cleared by the hardware when done, a few cycles */
    }
}

void ptp_clock_start(void)
{
    nominal_addend = (uint32_t)(((uint64_t)OVERFLOWS_PER_S << 32) / HAL_RCC_GetHCLKFreq());

    ETH->MACIMR |= ETH_MACIMR_TSTIM; /* no time stamp interrupts */
    ETH->PTPTSCR = ETH_PTPTSCR_TSE        /* clock on */
                   | ETH_PTPTSCR_TSSARFE  /* stamp all received frames, not only PTP */
                   | ETH_PTPTSCR_TSSSR;   /* fraction counts 0 to 999999999, in ns */
    ETH->PTPSSIR = INCREMENT_NS;
    ETH->PTPTSAR = nominal_addend;
    command(ETH_PTPTSCR_TSARU);
    ETH->PTPTSCR |= ETH_PTPTSCR_TSFCU; /* speed set by the addend */
    ETH->PTPTSHUR = 0;
    ETH->PTPTSLUR = 0;
    command(ETH_PTPTSCR_TSSTI);
}

int64_t ptp_clock_now_ns(void)
{
    uint32_t seconds, nanoseconds;
    do { /* the second can change between the two reads */
        seconds = ETH->PTPTSHR;
        nanoseconds = ETH->PTPTSLR;
    } while (seconds != ETH->PTPTSHR);
    return (int64_t)seconds * NS_PER_S + nanoseconds;
}

void ptp_clock_step(int64_t step_ns)
{
    uint64_t size = step_ns < 0 ? (uint64_t)-step_ns : (uint64_t)step_ns;
    taskENTER_CRITICAL();
    ETH->PTPTSHUR = (uint32_t)(size / NS_PER_S);
    ETH->PTPTSLUR = (uint32_t)(size % NS_PER_S) | (step_ns < 0 ? SUBTRACT : 0);
    command(ETH_PTPTSCR_TSSTU);
    taskEXIT_CRITICAL();
}

void ptp_clock_set_rate(int32_t ppb)
{
    int64_t change = (int64_t)nominal_addend * ppb / NS_PER_S;
    ETH->PTPTSAR = (uint32_t)(nominal_addend + change);
    command(ETH_PTPTSCR_TSARU);
}
