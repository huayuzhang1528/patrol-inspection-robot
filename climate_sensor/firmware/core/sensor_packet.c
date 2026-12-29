#include "sensor_packet.h"

#define MAGIC 0x534E4F44u /* "SNOD" */
#define VERSION 1u

static uint8_t *put(uint8_t *p, uint64_t value, int bytes)
{
    while (bytes--)
        *p++ = (uint8_t)(value >> (8 * bytes));
    return p;
}

static uint64_t get(const uint8_t **p, int bytes)
{
    uint64_t value = 0;
    while (bytes--)
        value = value << 8 | *(*p)++;
    return value;
}

/* The CRC-32 of Ethernet and zip, bit by bit. */
static uint32_t crc32(const uint8_t *data, uint32_t size)
{
    uint32_t crc = 0xFFFFFFFFu;
    while (size--) {
        crc ^= *data++;
        for (int bit = 0; bit < 8; bit++)
            crc = crc & 1u ? crc >> 1 ^ 0xEDB88320u : crc >> 1;
    }
    return ~crc;
}

void sensor_packet_write(uint8_t out[SENSOR_PACKET_SIZE], const sensor_packet_t *packet)
{
    uint8_t *p = out;
    p = put(p, MAGIC, 4);
    p = put(p, VERSION, 1);
    p = put(p, packet->flags, 1);
    p = put(p, SENSOR_PACKET_SIZE, 2);
    p = put(p, packet->sequence, 4);
    p = put(p, (uint64_t)packet->time_ns, 8);
    p = put(p, (uint32_t)packet->temperature_centi, 4);
    p = put(p, packet->humidity_centi, 4);
    p = put(p, (uint32_t)packet->hw_offset_ns, 4);
    p = put(p, (uint32_t)packet->sw_offset_ns, 4);
    p = put(p, packet->delay_ns, 4);
    p = put(p, (uint32_t)packet->rate_ppb, 4);
    p = put(p, packet->boot_id, 4);
    put(p, crc32(out, SENSOR_PACKET_SIZE - 4), 4);
}

bool sensor_packet_read(const uint8_t *in, uint32_t size, sensor_packet_t *packet)
{
    if (size != SENSOR_PACKET_SIZE)
        return false;
    const uint8_t *p = in, *crc = in + SENSOR_PACKET_SIZE - 4;
    if (get(&crc, 4) != crc32(in, SENSOR_PACKET_SIZE - 4) || get(&p, 4) != MAGIC
        || get(&p, 1) != VERSION)
        return false;
    packet->flags = (uint8_t)get(&p, 1);
    if (get(&p, 2) != SENSOR_PACKET_SIZE)
        return false;
    packet->sequence = (uint32_t)get(&p, 4);
    packet->time_ns = (int64_t)get(&p, 8);
    packet->temperature_centi = (int32_t)get(&p, 4);
    packet->humidity_centi = (uint32_t)get(&p, 4);
    packet->hw_offset_ns = (int32_t)get(&p, 4);
    packet->sw_offset_ns = (int32_t)get(&p, 4);
    packet->delay_ns = (uint32_t)get(&p, 4);
    packet->rate_ppb = (int32_t)get(&p, 4);
    packet->boot_id = (uint32_t)get(&p, 4);
    return true;
}
