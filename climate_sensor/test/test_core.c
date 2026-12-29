/* Tests of the hardware-independent code, run on the computer: colcon test */
#include "clock_sync.h"
#include "ntp.h"
#include "sensor_packet.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures, checks;

#define CHECK(x)                                                    \
    do {                                                            \
        checks++;                                                   \
        if (!(x)) {                                                 \
            failures++;                                             \
            printf("%s:%d failed: %s\n", __FILE__, __LINE__, #x);   \
        }                                                           \
    } while (0)

static void write_time(uint8_t *p, uint32_t seconds, uint32_t fraction)
{
    for (int i = 0; i < 4; i++) {
        p[i] = (uint8_t)(seconds >> (24 - 8 * i));
        p[4 + i] = (uint8_t)(fraction >> (24 - 8 * i));
    }
}

static void test_ntp(void)
{
    CHECK(ntp_to_unix_ns(2208988800u, 0) == 0);
    CHECK(ntp_to_unix_ns(2208988801u, 0x80000000u) == 1500000000LL);
    CHECK(ntp_to_unix_ns(0, 0) == 2085978496LL * 1000000000LL); /* 2036-02-07 06:28:16 UTC */

    uint8_t packet[NTP_PACKET_SIZE];
    uint64_t cookie = 0x0123456789ABCDEFull;
    ntp_write_request(packet, cookie);
    CHECK(packet[0] == 0x23); /* no leap warning, version 4, client */
    CHECK(packet[40] == 0x01 && packet[47] == 0xEF);

    /* the server's answer */
    memcpy(packet + 24, packet + 40, 8);
    packet[0] = 0x24;
    packet[1] = 2;
    write_time(packet + 32, 3976000000u, 0x40000000u);
    write_time(packet + 40, 3976000000u, 0x80000000u);
    ntp_reply_t reply;
    CHECK(ntp_read_reply(packet, sizeof packet, cookie, &reply) == NTP_OK);
    CHECK(reply.transmit_ns - reply.receive_ns == 250000000);
    CHECK(reply.receive_ns == (3976000000LL - 2208988800LL) * 1000000000LL + 250000000);

    /* our own server */
    uint8_t question[NTP_PACKET_SIZE];
    ntp_write_request(question, cookie);
    int64_t t2 = 1798500000123456789LL, t3 = t2 + 41000;
    CHECK(ntp_write_reply(question, sizeof question, t2, t3));
    CHECK(ntp_read_reply(question, sizeof question, cookie, &reply) == NTP_OK);
    CHECK(llabs(reply.receive_ns - t2) <= 1 && llabs(reply.transmit_ns - t3) <= 1);
    CHECK(!ntp_write_reply(question, sizeof question, t2, t3)); /* a reply is not a request */

    CHECK(ntp_read_reply(packet, sizeof packet - 1, cookie, &reply) == NTP_BAD_PACKET);
    CHECK(ntp_read_reply(packet, sizeof packet, cookie + 1, &reply) == NTP_NOT_MINE);
    packet[0] = 0x23;
    CHECK(ntp_read_reply(packet, sizeof packet, cookie, &reply) == NTP_BAD_PACKET);
    packet[0] = 0xE4;
    CHECK(ntp_read_reply(packet, sizeof packet, cookie, &reply) == NTP_UNSYNCED);
    packet[0] = 0x24;
    packet[1] = 0;
    memcpy(packet + 12, "RATE", 4);
    CHECK(ntp_read_reply(packet, sizeof packet, cookie, &reply) == NTP_RATE_LIMITED);
}

static void test_sensor_packet(void)
{
    sensor_packet_t in = {SENSOR_FLAG_SYNCED, 4000000000u, 1798500000123456789LL, -1234, 4567,
                          -250, 81234, 95000, -35123, 0xDEADBEEFu}, out;
    uint8_t bytes[SENSOR_PACKET_SIZE];
    sensor_packet_write(bytes, &in);
    CHECK(memcmp(bytes, "SNOD", 4) == 0);
    CHECK(sensor_packet_read(bytes, sizeof bytes, &out));
    CHECK(out.flags == in.flags && out.sequence == in.sequence && out.time_ns == in.time_ns);
    CHECK(out.temperature_centi == -1234 && out.humidity_centi == 4567);
    CHECK(out.hw_offset_ns == -250 && out.sw_offset_ns == 81234 && out.delay_ns == 95000);
    CHECK(out.rate_ppb == -35123 && out.boot_id == 0xDEADBEEFu);
    CHECK(!sensor_packet_read(bytes, sizeof bytes - 1, &out));
    int accepted = 0;
    for (unsigned bit = 0; bit < 8 * sizeof bytes; bit++) {
        bytes[bit / 8] ^= (uint8_t)(1u << bit % 8);
        accepted += sensor_packet_read(bytes, sizeof bytes, &out);
        bytes[bit / 8] ^= (uint8_t)(1u << bit % 8);
    }
    CHECK(accepted == 0);
}

/* A clock with a crystal that is off, and a network with random delays. */
typedef struct {
    double true_ns, local_ns, crystal_ppb, rate_ppb;
} world_t;

static double uniform(double low, double high)
{
    return low + (high - low) * rand() / RAND_MAX;
}

static void pass(world_t *w, double ns)
{
    w->true_ns += ns;
    w->local_ns += ns * (1 + (w->crystal_ppb + w->rate_ppb) * 1e-9);
}

/* One exchange and what the board does with it. slow: a queue delays the reply. */
static clock_command_t exchange(world_t *w, clock_sync_t *sync, double slow_ns)
{
    int64_t t1 = (int64_t)w->local_ns;
    pass(w, uniform(40e3, 60e3));
    int64_t t2 = (int64_t)w->true_ns;
    pass(w, 20e3);
    int64_t t3 = (int64_t)w->true_ns;
    pass(w, uniform(40e3, 60e3) + slow_ns);
    clock_sample_t s = clock_sample(t1, t2, t3, (int64_t)w->local_ns);
    clock_command_t c = clock_sync_update(sync, s, 2.0);
    if (c.action == CLOCK_STEP)
        w->local_ns += (double)c.step_ns;
    if (c.action != CLOCK_KEEP)
        w->rate_ppb = c.rate_ppb;
    pass(w, 2e9);
    return c;
}

static void test_clock_sync(double crystal_ppm)
{
    clock_sample_t s = clock_sample(1000, 5000, 5200, 1600); /* 4000 behind, 200 + 200 on the way */
    CHECK(s.offset_ns == 3800 && s.delay_ns == 400);

    world_t w = {1e15, 0, crystal_ppm * 1000, 0};
    clock_sync_t sync;
    clock_sync_init(&sync);
    CHECK(exchange(&w, &sync, 0).action == CLOCK_STEP);
    CHECK(!sync.synced);

    double worst = 0;
    for (int i = 0; i < 300; i++) {
        double slow = i % 7 == 3 ? 5e6 : 0; /* every seventh reply comes 5 ms late */
        clock_command_t c = exchange(&w, &sync, slow);
        CHECK(c.action != CLOCK_STEP);
        CHECK(slow == 0 || c.action == CLOCK_KEEP);
        if (i > 100 && fabs(w.local_ns - w.true_ns) > worst)
            worst = fabs(w.local_ns - w.true_ns);
    }
    CHECK(sync.synced);
    CHECK(clock_sync_interval_ms(&sync, 2000) == 2000);
    CHECK(worst < 20e3); /* the delays differ by up to 20 us, so up to 10 us of offset noise */
    CHECK(fabs(sync.integral_ppb + w.crystal_ppb) < 2000);
    printf("  crystal %+.0f ppm: error after settling at most %.1f us\n", crystal_ppm, worst / 1e3);

    for (int i = 0; i < 5; i++)
        clock_sync_missed(&sync);
    CHECK(!sync.synced);

    CHECK(clock_sync_interval_ms(&sync, 2000) == 250);

    w.local_ns += 1e9; /* somebody changed the server's time */
    CHECK(exchange(&w, &sync, 0).action == CLOCK_STEP);
}

int main(void)
{
    srand(1);
    test_ntp();
    test_sensor_packet();
    test_clock_sync(35);
    test_clock_sync(-80);
    printf("%d checks, %d failures\n", checks, failures);
    return failures != 0;
}
