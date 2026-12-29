/* The UDP message from the board to the computer, 52 bytes, big-endian.
 *
 *  0  u32  magic "SNOD"            28  i32  offset from hardware timestamps [ns]
 *  4  u8   version                 32  i32  offset from software timestamps [ns]
 *  5  u8   flags                   36  u32  network delay [ns]
 *  6  u16  size of the message     40  i32  clock rate correction [ppb]
 *  8  u32  sequence number         44  u32  random number drawn at power-up
 * 12  i64  time of the measurement 48  u32  CRC-32 of everything before
 * 20  i32  temperature [0.01 C]
 * 24  u32  humidity [0.01 %]
 *
 * The time is in ns since 1970-01-01 and only valid with SENSOR_FLAG_SYNCED. */
#ifndef SENSOR_PACKET_H
#define SENSOR_PACKET_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SENSOR_PACKET_SIZE 52

#define SENSOR_FLAG_SYNCED 0x01u    /* the clock follows the server */
#define SENSOR_FLAG_READING 0x02u   /* temperature and humidity are valid */
#define SENSOR_FLAG_SIMULATED 0x80u /* made by simulated_board, not by a sensor */

typedef struct {
    uint8_t flags;
    uint32_t sequence;
    int64_t time_ns;
    int32_t temperature_centi;
    uint32_t humidity_centi;
    int32_t hw_offset_ns;
    int32_t sw_offset_ns;
    uint32_t delay_ns;
    int32_t rate_ppb;
    uint32_t boot_id;
} sensor_packet_t;

void sensor_packet_write(uint8_t out[SENSOR_PACKET_SIZE], const sensor_packet_t *packet);

/* False if the size, magic, version or CRC is wrong. */
bool sensor_packet_read(const uint8_t *in, uint32_t size, sensor_packet_t *packet);

#ifdef __cplusplus
}
#endif

#endif
