#include "clock_sync.h"

#include <string.h>

#define STEP_LIMIT_NS 10000000   /* 10 ms: farther off than this is corrected by a step */
#define SYNCED_LIMIT_NS 1000000  /* 1 ms */
#define GOOD_TO_SYNC 4           /* exchanges in a row to become synced */
#define BAD_TO_LOSE 5            /* and to lose it again */
#define FAST_INTERVAL_MS 250
#define DELAY_MARGIN_NS 200000   /* 0.2 ms slower than the best recent exchange */
#define MAX_RATE_PPB 500000      /* 500 ppm, more than any crystal is off */

/* Share of the offset that is removed per exchange, and how fast the integral learns. */
#define KP 0.3
#define KI 0.05

static double limit(double x, double max)
{
    return x > max ? max : x < -max ? -max : x;
}

clock_sample_t clock_sample(int64_t t1, int64_t t2, int64_t t3, int64_t t4)
{
    clock_sample_t s;
    s.offset_ns = ((t2 - t1) + (t3 - t4)) / 2;
    s.delay_ns = (t4 - t1) - (t3 - t2);
    return s;
}

void clock_sync_init(clock_sync_t *sync)
{
    memset(sync, 0, sizeof *sync);
}

static void judge(clock_sync_t *sync, bool good)
{
    sync->good = good ? sync->good + 1 : 0;
    sync->bad = good ? 0 : sync->bad + 1;
    if (sync->good >= GOOD_TO_SYNC)
        sync->synced = true;
    if (sync->bad >= BAD_TO_LOSE)
        sync->synced = false;
}

/* A packet that waited somewhere has a long delay and a wrong offset. True if this exchange
 * is about as quick as the best of the recent ones. */
static bool quick_enough(clock_sync_t *sync, int64_t delay_ns)
{
    sync->delays[sync->count++ % CLOCK_SYNC_WINDOW] = delay_ns;
    uint32_t n = sync->count < CLOCK_SYNC_WINDOW ? sync->count : CLOCK_SYNC_WINDOW;
    int64_t best = sync->delays[0];
    for (uint32_t i = 1; i < n; i++)
        if (sync->delays[i] < best)
            best = sync->delays[i];
    return delay_ns <= best + DELAY_MARGIN_NS;
}

clock_command_t clock_sync_update(clock_sync_t *sync, clock_sample_t sample, double interval_s)
{
    clock_command_t command = {CLOCK_KEEP, 0, 0};
    int64_t offset = sample.offset_ns;

    if (sample.delay_ns < 0 || interval_s <= 0) { /* a clock was set during the exchange */
        judge(sync, false);
        return command;
    }
    if (!quick_enough(sync, sample.delay_ns)) {
        sync->rejected++;
        return command;
    }
    sync->rejected = 0;

    if (!sync->stepped || offset > STEP_LIMIT_NS || offset < -STEP_LIMIT_NS) {
        sync->stepped = true;
        sync->synced = false;
        sync->good = sync->bad = 0;
        command.action = CLOCK_STEP;
        command.step_ns = offset;
        command.rate_ppb = (int32_t)sync->integral_ppb;
        return command;
    }

    /* PI controller. offset / interval is the rate that removes the offset in one interval. */
    double rate = limit((double)offset / interval_s, MAX_RATE_PPB);
    sync->integral_ppb = limit(sync->integral_ppb + KI * rate, MAX_RATE_PPB);
    command.action = CLOCK_ADJUST;
    command.rate_ppb = (int32_t)limit(KP * rate + sync->integral_ppb, MAX_RATE_PPB);
    judge(sync, offset < SYNCED_LIMIT_NS && offset > -SYNCED_LIMIT_NS);
    return command;
}

uint32_t clock_sync_interval_ms(const clock_sync_t *sync, uint32_t normal_ms)
{
    return sync->synced || normal_ms < FAST_INTERVAL_MS ? normal_ms : FAST_INTERVAL_MS;
}

void clock_sync_missed(clock_sync_t *sync)
{
    judge(sync, false);
}
