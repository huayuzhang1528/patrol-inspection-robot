/* The clock inside the Ethernet peripheral.
 *
 * It counts nanoseconds and stamps every frame at the moment it passes the wire side of the
 * peripheral, so interrupts and tasks do not add to the times. The rest of the program uses
 * the same clock. */
#ifndef PTP_CLOCK_H
#define PTP_CLOCK_H

#include <stdint.h>

/* After HAL_ETH_Init(). Starts at 1970-01-01. */
void ptp_clock_start(void);

int64_t ptp_clock_now_ns(void);

/* Adds step_ns, which may be negative, without stopping the clock. */
void ptp_clock_step(int64_t step_ns);

/* Makes the clock run faster (+) or slower (-) by parts per billion. */
void ptp_clock_set_rate(int32_t ppb);

#endif
