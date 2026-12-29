/* lwIP network interface for the STM32F7 Ethernet peripheral and the LAN8742 on the board,
 * with hardware time stamps. */
#ifndef ETHERNETIF_H
#define ETHERNETIF_H

#include <stdbool.h>
#include <stdint.h>

#include "lwip/err.h"
#include "lwip/netif.h"

err_t ethernetif_init(struct netif *netif);

/* When a received packet arrived at the peripheral. */
bool ethernetif_rx_time(const struct pbuf *p, int64_t *time_ns);

/* When the latest NTP request left it. Every value is given out once. */
bool ethernetif_take_ntp_tx_time(int64_t *time_ns);

#endif
