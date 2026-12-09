/*
 * The NTP server on the Pico 2 W's Wi-Fi, station and AP (plans/ntp-server.md,
 * "Network paths"): a UDP PCB on port 123 on the CYW43439's lwIP.
 *
 * lwIP runs in the background (pico_cyw43_arch_lwip_threadsafe_background):
 * the receive callback stamps each datagram with time_us_64() first and
 * queues it; ntp_wifi_poll() builds the replies in the main loop, where the
 * time model lives (core/ntp_server.h), and stamps each just before its
 * send under the lwIP lock. The time between the two stamps doesn't reach
 * the client's offset.
 */
#ifndef NTP_WIFI_H
#define NTP_WIFI_H

#include <stdbool.h>
#include <stdint.h>

#include "ntp_server.h"

/* After web_init() succeeded. False if the PCB could not be made. */
bool ntp_wifi_init(ntp_server_t *srv);

/* Main loop: answer the queued requests. True if any was handled. */
bool ntp_wifi_poll(void);

typedef struct {
    uint32_t datagrams;    /* received on port 123            */
    uint32_t queue_full;   /* dropped: queue full or too long */
    uint32_t send_errors;
} ntp_wifi_stats_t;

void ntp_wifi_get_stats(ntp_wifi_stats_t *st);

#endif
