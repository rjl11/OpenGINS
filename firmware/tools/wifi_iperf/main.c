/*
 * Wi-Fi iperf test build for the Pico 2 W: joins WIFI_SSID and runs lwIP's
 * iperf2-compatible TCP server on port 5001. Nothing else runs, so the result
 * is the CYW43439 link and lwIP alone. Based on pico-examples'
 * pico_w/wifi/iperf/picow_iperf.c (Copyright (c) 2022 Raspberry Pi (Trading)
 * Ltd., BSD-3-Clause). Usage in README.md.
 */
#include <stdio.h>

#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"
#include "hardware/clocks.h"

#include "lwip/apps/lwiperf.h"
#include "lwip/ip4_addr.h"
#include "lwip/netif.h"

#ifdef IPERF_CLIENT_IP
static volatile bool s_client_busy;
#endif

static void iperf_report(void *arg, enum lwiperf_report_type type,
                         const ip_addr_t *local_addr, u16_t local_port,
                         const ip_addr_t *remote_addr, u16_t remote_port,
                         u32_t bytes, u32_t ms, u32_t kbit_s)
{
    (void)arg; (void)local_addr; (void)local_port; (void)remote_port;
    static const char *const names[] = {
        "server done", "server remote abort", "server local abort",
        "client done", "client remote abort", "client local abort",
    };
    const char *name = (unsigned)type < 6 ? names[type] : "?";
    printf("[iperf] %s, peer %s: %lu bytes in %lu ms = %.2f Mbit/s\n",
           name, ipaddr_ntoa(remote_addr), (unsigned long)bytes, (unsigned long)ms,
           kbit_s / 1000.0);
#ifdef IPERF_CLIENT_IP
    if (type >= LWIPERF_TCP_DONE_CLIENT) {
        s_client_busy = false;
    }
#endif
}

static bool join(void)
{
    uint32_t auth = WIFI_PASSWORD[0] ? CYW43_AUTH_WPA2_AES_PSK : CYW43_AUTH_OPEN;
    printf("[iperf] joining \"%s\" (%s)\n", WIFI_SSID, WIFI_PASSWORD[0] ? "WPA2" : "open");
    if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD[0] ? WIFI_PASSWORD : NULL,
                                           auth, 30000) != 0) {
        printf("[iperf] join failed\n");
        return false;
    }
    return true;
}

int main(void)
{
    stdio_init_all();
    sleep_ms(2000); /* time to open the USB serial port */
    printf("\n[iperf] Wi-Fi iperf test, sys clock %lu MHz, TCP window %d x MSS\n",
           (unsigned long)(clock_get_hz(clk_sys) / 1000000), IPERF_WND_MSS);

    if (cyw43_arch_init() != 0) {
        printf("[iperf] CYW43 init failed\n");
        return 1;
    }
    cyw43_arch_enable_sta_mode();
    /* Power save off: the measurement is of the link, not of the PM mode. */
    cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);

    while (!join()) {
        sleep_ms(2000);
    }

#ifdef IPERF_CLIENT_IP
    ip_addr_t peer;
    ipaddr_aton(IPERF_CLIENT_IP, &peer);
    printf("[iperf] %s: client, a 10 s test to %s:5001 every 15 s (there: iperf -s -i 1)\n",
           ip4addr_ntoa(netif_ip4_addr(netif_default)), IPERF_CLIENT_IP);
    uint64_t next_client = time_us_64();
#else
    cyw43_arch_lwip_begin();
    printf("[iperf] server on %s:5001 (iperf2: iperf -c %s -i 1 -t 10)\n",
           ip4addr_ntoa(netif_ip4_addr(netif_default)),
           ip4addr_ntoa(netif_ip4_addr(netif_default)));
    lwiperf_start_tcp_server_default(iperf_report, NULL);
    cyw43_arch_lwip_end();
#endif

    bool led = false;
    for (unsigned tick = 0;; tick++) {
        /* LED blinks at 1 Hz while joined; RSSI every 10 s; rejoin if the
         * link drops. */
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led = !led);
        sleep_ms(500);
        int32_t rssi;
        if (tick % 20 == 0 && cyw43_wifi_get_rssi(&cyw43_state, &rssi) == 0) {
            printf("[iperf] rssi %ld dBm\n", (long)rssi);
        }
#ifdef IPERF_CLIENT_IP
        if (!s_client_busy && time_us_64() >= next_client) {
            next_client = time_us_64() + 15 * 1000 * 1000;
            cyw43_arch_lwip_begin();
            s_client_busy = lwiperf_start_tcp_client_default(&peer, iperf_report, NULL) != NULL;
            cyw43_arch_lwip_end();
            if (!s_client_busy) {
                printf("[iperf] client start failed\n");
            }
        }
#endif
        if (cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_JOIN) {
            printf("[iperf] link lost, rejoining\n");
            while (!join()) {
                sleep_ms(2000);
            }
        }
    }
}
