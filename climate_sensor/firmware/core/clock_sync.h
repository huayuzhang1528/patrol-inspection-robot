/* Keeps a local clock on the time of an NTP server.
 *
 * Every exchange gives four times: T1 request sent and T4 reply received on the local clock,
 * T2 request received and T3 reply sent on the server's clock. From them
 *
 *     offset = ((T2 - T1) + (T3 - T4)) / 2     how far the local clock is behind
 *     delay  =  (T4 - T1) - (T3 - T2)          time spent on the network, both ways
 *
 * A large offset is corrected at once, by a step. After that the clock is only made to run
 * a little faster or slower, so time never jumps. */
#ifndef CLOCK_SYNC_H
#define CLOCK_SYNC_H

#include <stdbool.h>
#include <stdint.h>

#define CLOCK_SYNC_WINDOW 8

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int64_t offset_ns;
    int64_t delay_ns;
} clock_sample_t;

typedef enum {
    CLOCK_KEEP,   /* sample not used, change nothing */
    CLOCK_STEP,   /* add step_ns to the clock and set its rate */
    CLOCK_ADJUST, /* only set the rate */
} clock_action_t;

typedef struct {
    clock_action_t action;
    int64_t step_ns;
    int32_t rate_ppb; /* + makes the local clock run faster, parts per billion */
} clock_command_t;

typedef struct {
    int64_t delays[CLOCK_SYNC_WINDOW]; /* of the latest exchanges */
    uint32_t count;
    double integral_ppb; /* what the crystal is off by, learned over time */
    int32_t good, bad;   /* exchanges in a row below and above the limit for "synced" */
    int32_t rejected;    /* slow exchanges in a row */
    bool stepped;
    bool synced;
} clock_sync_t;

clock_sample_t clock_sample(int64_t t1, int64_t t2, int64_t t3, int64_t t4);

void clock_sync_init(clock_sync_t *sync);

/* Takes one exchange and says what to do with the clock. `interval_s` is the time since the
 * last exchange. */
clock_command_t clock_sync_update(clock_sync_t *sync, clock_sample_t sample, double interval_s);

/* How long to wait until the next exchange: the normal interval while synchronized, and only
 * 0.25 s otherwise, so that a start or a changed server time is dealt with in about a second. */
uint32_t clock_sync_interval_ms(const clock_sync_t *sync, uint32_t normal_ms);

/* To be called when an exchange got no answer. */
void clock_sync_missed(clock_sync_t *sync);

#ifdef __cplusplus
}
#endif

#endif
