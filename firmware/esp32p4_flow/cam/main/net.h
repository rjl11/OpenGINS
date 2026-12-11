// Ethernet on the Waveshare ESP32-P4-ETH (internal EMAC + IP101 PHY) and the flow_link UDP link:
// flow frames out to CONFIG_CAM_FLOW_DEST_IP:CONFIG_CAM_FLOW_PORT, and replies to the Pico's
// clock sync requests (FLOW_MSG_TIME_REQ) on the same port, timed by esp_timer_get_time().
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Starts the Ethernet driver, DHCP (or the static address) and the UDP socket with its receive
// task on core 0. Returns false if the hardware can't be set up; the link may come up later.
bool net_start(void);

// True once the interface has an IP address.
bool net_up(void);

// Sends one datagram: to the last clock sync requester once there is one (the Pico), else to
// CONFIG_CAM_FLOW_DEST_IP. False while the link is down or on error.
bool net_send_flow(const uint8_t *frame, size_t len);

// Counters for the status line.
typedef struct {
    uint32_t sent, send_err, time_req, time_resp;
} net_stats_t;
void net_get_stats(net_stats_t *s);
