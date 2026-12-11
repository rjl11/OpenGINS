#include "net.h"

#include <stdio.h>
#include <string.h>

#include "esp_eth.h"
#include "esp_eth_phy_ip101.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"

#include "flow_link.h"

// Waveshare ESP32-P4-ETH: SMI on GPIO 31 (MDC) and 52 (MDIO), PHY reset on GPIO 51, PHY address 1,
// the RMII data and clock pins at the EMAC defaults (as in Waveshare's 11_ethernetbasic).
#define ETH_MDC_GPIO 31
#define ETH_MDIO_GPIO 52
#define ETH_PHY_RST_GPIO 51
#define ETH_PHY_ADDR 1

static volatile bool s_up;
static int s_sock = -1;
static struct sockaddr_in s_dest;
// The last clock sync requester (the Pico): flow frames go there once it has asked, so its address
// doesn't have to be configured. Until then they go to CONFIG_CAM_FLOW_DEST_IP.
static struct sockaddr_in s_peer;
static volatile bool s_have_peer;
static volatile net_stats_t s_stats;

static void on_eth(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)data;
    if (id == ETHERNET_EVENT_CONNECTED) printf("eth: link up\n");
    else if (id == ETHERNET_EVENT_DISCONNECTED) {
        printf("eth: link down\n");
        s_up = false;
    }
}

static void on_ip(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)id;
    const ip_event_got_ip_t *e = data;
    printf("eth: ip " IPSTR " mask " IPSTR " gw " IPSTR "; flow frames to %s:%d\n", IP2STR(&e->ip_info.ip),
           IP2STR(&e->ip_info.netmask), IP2STR(&e->ip_info.gw), CONFIG_CAM_FLOW_DEST_IP, CONFIG_CAM_FLOW_PORT);
    s_up = true;
}

// Answers each FLOW_MSG_TIME_REQ at once, to the address it came from, with this unit's clock
// (esp_timer, the clock the flow frames are stamped with).
static void rx_task(void *arg)
{
    (void)arg;
    uint8_t b[128];
    for (;;) {
        struct sockaddr_in from;
        socklen_t fl = sizeof from;
        const int n = recvfrom(s_sock, b, sizeof b, 0, (struct sockaddr *)&from, &fl);
        const int64_t rx_us = esp_timer_get_time();
        if (n <= 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        uint8_t type = 0;
        uint32_t seq = 0;
        const int len = flow_link_check(b, (size_t)n, &type);
        if (len < 0 || type != FLOW_MSG_TIME_REQ ||
            flow_link_decode_time_req(&b[FLOW_LINK_HEADER_LEN], (size_t)len, &seq) != 0)
            continue;
        s_stats.time_req++;
        if (!s_have_peer || s_peer.sin_addr.s_addr != from.sin_addr.s_addr || s_peer.sin_port != from.sin_port) {
            s_peer = from;
            s_have_peer = true;
            printf("eth: clock sync from %s:%d, flow frames now go there\n", inet_ntoa(from.sin_addr), ntohs(from.sin_port));
        }
        flow_msg_time_resp_t r = {.seq = seq, .unit_rx_us = (uint64_t)rx_us};
        uint8_t out[FLOW_LINK_TIME_RESP_FRAME_LEN];
        r.turnaround_us = (uint32_t)(esp_timer_get_time() - rx_us);
        const size_t k = flow_link_encode_time_resp(&r, out, sizeof out);
        if (sendto(s_sock, out, k, 0, (struct sockaddr *)&from, sizeof from) == (int)k) s_stats.time_resp++;
    }
}

bool net_start(void)
{
    if (esp_netif_init() != ESP_OK) return false;
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return false;

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr = ETH_PHY_ADDR;
    phy_cfg.reset_gpio_num = ETH_PHY_RST_GPIO;
    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac_cfg.smi_gpio.mdc_num = ETH_MDC_GPIO;
    emac_cfg.smi_gpio.mdio_num = ETH_MDIO_GPIO;
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_cfg);
    if (!mac || !phy) {
        printf("eth: MAC or PHY setup failed\n");
        return false;
    }
    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth = NULL;
    if (esp_eth_driver_install(&eth_cfg, &eth) != ESP_OK) {
        printf("eth: driver install failed (is the IP101 at address %d?)\n", ETH_PHY_ADDR);
        return false;
    }

    esp_netif_config_t ncfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *netif = esp_netif_new(&ncfg);
#if CONFIG_CAM_ETH_STATIC
    esp_netif_dhcpc_stop(netif);
    esp_netif_ip_info_t ip = {0};
    ip.ip.addr = esp_ip4addr_aton(CONFIG_CAM_ETH_IP);
    ip.netmask.addr = esp_ip4addr_aton(CONFIG_CAM_ETH_NETMASK);
    ip.gw.addr = esp_ip4addr_aton(CONFIG_CAM_ETH_GW);
    esp_netif_set_ip_info(netif, &ip);
#endif
    esp_netif_attach(netif, esp_eth_new_netif_glue(eth));
    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, on_eth, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, on_ip, NULL);
    if (esp_eth_start(eth) != ESP_OK) {
        printf("eth: start failed\n");
        return false;
    }

    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_sock < 0) return false;
    const int one = 1;
    setsockopt(s_sock, SOL_SOCKET, SO_BROADCAST, &one, sizeof one);
    struct sockaddr_in local = {.sin_family = AF_INET, .sin_port = htons(CONFIG_CAM_FLOW_PORT),
                                .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(s_sock, (struct sockaddr *)&local, sizeof local) != 0) printf("eth: bind to %d failed\n", CONFIG_CAM_FLOW_PORT);
    s_dest.sin_family = AF_INET;
    s_dest.sin_port = htons(CONFIG_CAM_FLOW_PORT);
    s_dest.sin_addr.s_addr = inet_addr(CONFIG_CAM_FLOW_DEST_IP);
    xTaskCreatePinnedToCore(rx_task, "flow_rx", 4096, NULL, 6, NULL, 0);
#if CONFIG_CAM_ETH_STATIC
    printf("eth: started (EMAC + IP101), static address %s\n", CONFIG_CAM_ETH_IP);
#else
    printf("eth: started (EMAC + IP101), DHCP\n");
#endif
    return true;
}

bool net_up(void)
{
    return s_up;
}

bool net_send_flow(const uint8_t *frame, size_t len)
{
    if (!s_up || s_sock < 0) return false;
    const struct sockaddr_in *to = s_have_peer ? &s_peer : &s_dest;
    if (sendto(s_sock, frame, len, 0, (const struct sockaddr *)to, sizeof *to) == (int)len) {
        s_stats.sent++;
        return true;
    }
    s_stats.send_err++;
    return false;
}

void net_get_stats(net_stats_t *s)
{
    s->sent = s_stats.sent;
    s->send_err = s_stats.send_err;
    s->time_req = s_stats.time_req;
    s->time_resp = s_stats.time_resp;
}
