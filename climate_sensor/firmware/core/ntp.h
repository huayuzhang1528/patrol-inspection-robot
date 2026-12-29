/* NTP messages (RFC 5905), without any network or hardware code.
 *
 * All times are nanoseconds since 1970-01-01 in an int64_t. */
#ifndef NTP_H
#define NTP_H

#include <stdbool.h>
#include <stdint.h>

#define NTP_PACKET_SIZE 48

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    NTP_OK,
    NTP_BAD_PACKET,   /* wrong size, mode or version */
    NTP_NOT_MINE,     /* does not answer the request that is waiting */
    NTP_UNSYNCED,     /* the server has no valid time itself */
    NTP_RATE_LIMITED, /* Kiss-o'-Death: ask less often */
} ntp_status_t;

typedef struct {
    int64_t receive_ns;  /* T2, when the server got the request */
    int64_t transmit_ns; /* T3, when the server sent the reply */
    uint8_t stratum;
} ntp_reply_t;

/* Writes a request. `cookie` goes into the transmit time field. A server copies this field
 * into its reply, so a random value shows which request a reply belongs to. The local time
 * never leaves the board. */
void ntp_write_request(uint8_t packet[NTP_PACKET_SIZE], uint64_t cookie);

ntp_status_t ntp_read_reply(const uint8_t *packet, uint32_t size, uint64_t cookie,
                            ntp_reply_t *reply);

/* NTP time format, 32 bits of seconds and 32 bits of fraction, to nanoseconds. NTP seconds
 * start again from zero in 2036: values below 2^31 are read as times after that. */
int64_t ntp_to_unix_ns(uint32_t seconds, uint32_t fraction);

/* The server's side: turns a request into the reply. False if it is not a request. */
bool ntp_write_reply(uint8_t packet[NTP_PACKET_SIZE], uint32_t size, int64_t receive_ns,
                     int64_t transmit_ns);

#ifdef __cplusplus
}
#endif

#endif
