/* Settings of the sensor node. */
#ifndef CONFIG_H
#define CONFIG_H

/* The board and the computer on one Ethernet cable. climate_receiver on the computer answers
 * the time requests and receives the sensor messages. */
#define BOARD_IP "192.168.10.2"
#define COMPUTER_IP "192.168.10.1"
#define NETMASK "255.255.255.0"
#define SENSOR_PORT 9870
#define TIME_PORT 9871

/* Locally administered address, not used by any manufacturer. */
#define BOARD_MAC {0x02, 0x53, 0x4E, 0x4F, 0x44, 0x01}

#define NTP_INTERVAL_MS 2000
#define NTP_TIMEOUT_MS 500
#define SENSOR_INTERVAL_MS 500

#endif
