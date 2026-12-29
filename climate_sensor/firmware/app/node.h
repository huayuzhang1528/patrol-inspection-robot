/* The work of the sensor node: time synchronization and sensor messages. */
#ifndef NODE_H
#define NODE_H

#include <stdbool.h>
#include <stdint.h>

/* Starts the network and the tasks. Before the scheduler starts. */
void node_start(uint32_t boot_id);

/* Reads the SHT31, in 0.01 degrees Celsius and 0.01 %. In main.c. */
bool board_read_sensor(int32_t *temperature_centi, uint32_t *humidity_centi);

/* Green LED: clock synchronized. Blue LED: changes with every message. In main.c. */
void board_show(bool synced, bool message_sent);

#endif
