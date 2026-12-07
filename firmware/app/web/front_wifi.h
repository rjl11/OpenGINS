/*
 * The front camera unit over the Pico 2 W's Wi-Fi (station or AP): a UDP PCB
 * on APP_ETH_FRONT_PORT on the CYW43439's lwIP, the via FRONT_VIA_WIFI of
 * core/front_link.h. So the unit and the Pico find each other on any Wi-Fi
 * network, DHCP included: the Pico's beacon goes to the subnet broadcast of
 * the station and the AP netif, and the unit's datagrams come back to the
 * address the beacon came from.
 *
 * lwIP runs in the background (pico_cyw43_arch_lwip_threadsafe_background):
 * the receive callback stamps each datagram with time_us_64() and queues
 * it; front_wifi_poll() hands the queue to front_link_rx() in the main
 * loop. Sends take the lwIP lock.
 */
#ifndef FRONT_WIFI_H
#define FRONT_WIFI_H

#include <stdbool.h>
#include <stdint.h>

/* After web_init() succeeded. False if the PCB could not be made. */
bool front_wifi_init(void);

/* Every pass of the core 0 loop. Returns true if it did work. */
bool front_wifi_poll(void);

typedef struct {
    uint32_t datagrams;   /* to the front unit's port on Wi-Fi     */
    uint32_t queue_full;  /* dropped, the queue was full           */
    uint32_t send_errors; /* lwIP refused a datagram               */
} front_wifi_stats_t;

void front_wifi_get_stats(front_wifi_stats_t *st);

#endif
