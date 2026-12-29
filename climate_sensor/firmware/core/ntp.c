#include "ntp.h"

#include <string.h>

#define NS_PER_S 1000000000LL
#define NTP_TO_UNIX_S 2208988800LL /* 1900-01-01 to 1970-01-01 */

#define VERSION 4u
#define MODE_CLIENT 3u
#define MODE_SERVER 4u
#define LEAP_UNSYNCED 3u
#define STRATUM 10u /* a server that follows its own clock */

/* Byte positions in the packet */
#define REFERENCE_ID 12
#define ORIGIN_TIME 24
#define RECEIVE_TIME 32
#define TRANSMIT_TIME 40

static uint32_t read_u32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static uint64_t read_u64(const uint8_t *p)
{
    return (uint64_t)read_u32(p) << 32 | read_u32(p + 4);
}

int64_t ntp_to_unix_ns(uint32_t seconds, uint32_t fraction)
{
    int64_t s = seconds;
    if (seconds < 0x80000000u)
        s += 1LL << 32;
    return (s - NTP_TO_UNIX_S) * NS_PER_S + (int64_t)(((uint64_t)fraction * NS_PER_S) >> 32);
}

void ntp_write_request(uint8_t packet[NTP_PACKET_SIZE], uint64_t cookie)
{
    memset(packet, 0, NTP_PACKET_SIZE);
    packet[0] = VERSION << 3 | MODE_CLIENT;
    for (int i = 0; i < 8; i++)
        packet[TRANSMIT_TIME + i] = (uint8_t)(cookie >> (56 - 8 * i));
}

ntp_status_t ntp_read_reply(const uint8_t *packet, uint32_t size, uint64_t cookie,
                            ntp_reply_t *reply)
{
    if (size < NTP_PACKET_SIZE)
        return NTP_BAD_PACKET;
    uint8_t leap = packet[0] >> 6, version = packet[0] >> 3 & 7u, mode = packet[0] & 7u;
    if (mode != MODE_SERVER || version < 3 || version > VERSION)
        return NTP_BAD_PACKET;
    if (read_u64(packet + ORIGIN_TIME) != cookie)
        return NTP_NOT_MINE;

    reply->stratum = packet[1];
    if (reply->stratum == 0)
        return memcmp(packet + REFERENCE_ID, "RATE", 4) == 0 ? NTP_RATE_LIMITED : NTP_UNSYNCED;
    if (leap == LEAP_UNSYNCED || reply->stratum > 15 || read_u64(packet + TRANSMIT_TIME) == 0)
        return NTP_UNSYNCED;

    reply->receive_ns = ntp_to_unix_ns(read_u32(packet + RECEIVE_TIME),
                                       read_u32(packet + RECEIVE_TIME + 4));
    reply->transmit_ns = ntp_to_unix_ns(read_u32(packet + TRANSMIT_TIME),
                                        read_u32(packet + TRANSMIT_TIME + 4));
    return NTP_OK;
}

static void write_time(uint8_t *p, int64_t unix_ns)
{
    uint32_t seconds = (uint32_t)(unix_ns / NS_PER_S + NTP_TO_UNIX_S);
    uint32_t fraction = (uint32_t)(((uint64_t)(unix_ns % NS_PER_S) << 32) / NS_PER_S);
    for (int i = 0; i < 4; i++) {
        p[i] = (uint8_t)(seconds >> (24 - 8 * i));
        p[4 + i] = (uint8_t)(fraction >> (24 - 8 * i));
    }
}

bool ntp_write_reply(uint8_t packet[NTP_PACKET_SIZE], uint32_t size, int64_t receive_ns,
                     int64_t transmit_ns)
{
    uint8_t version = packet[0] >> 3 & 7u;
    if (size < NTP_PACKET_SIZE || (packet[0] & 7u) != MODE_CLIENT || version < 3
        || version > VERSION)
        return false;
    memmove(packet + ORIGIN_TIME, packet + TRANSMIT_TIME, 8);
    packet[0] = (uint8_t)(version << 3 | MODE_SERVER);
    packet[1] = STRATUM;
    memset(packet + 2, 0, REFERENCE_ID - 2);
    memcpy(packet + REFERENCE_ID, "LOCL", 4);
    write_time(packet + REFERENCE_ID + 4, receive_ns); /* when the clock was last set */
    write_time(packet + RECEIVE_TIME, receive_ns);
    write_time(packet + TRANSMIT_TIME, transmit_ns);
    return true;
}
