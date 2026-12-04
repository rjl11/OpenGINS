#include "eth_netif.h"

#include <string.h>

#include "lwip/etharp.h"
#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"

#include "app_config.h"

/* Frames taken per poll: the main loop passes far more often than frames
 * arrive on a tractor LAN, and a burst waits in the chip's 16 KB. */
#define FRAMES_PER_POLL 8u

static struct netif      s_nif;
static bool              s_added;
static w5500_t          *s_w;
static eth_netif_stats_t s_st;
/* One frame, for sending (a pbuf chain is copied into it) and receiving. */
static uint8_t           s_frame[W5500_FRAME_MAX];

static err_t link_output(struct netif *nif, struct pbuf *p)
{
    (void)nif;
    if (s_w == NULL) {
        return ERR_IF;
    }
    if (p->tot_len > sizeof s_frame) {
        s_st.tx_errors++;
        return ERR_BUF;
    }
    u16_t n = pbuf_copy_partial(p, s_frame, p->tot_len, 0);
    /* The datasheet doesn't say whether the chip pads a short frame, so pad
     * to the 60-byte minimum here, as WIZnet's lwIP port does. */
    if (n < 60u) {
        memset(&s_frame[n], 0, 60u - n);
        n = 60u;
    }
    if (w5500_macraw_send(s_w, s_frame, n) != W5500_OK) {
        s_st.tx_errors++;
        return ERR_IF;
    }
    s_st.tx_frames++;
    return ERR_OK;
}

static err_t nif_init(struct netif *nif)
{
    nif->name[0] = 'e';
    nif->name[1] = '0';
    nif->mtu = 1500;
    nif->hwaddr_len = ETH_HWADDR_LEN;
    nif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET | NETIF_FLAG_IGMP;
    nif->output = etharp_output;
    nif->linkoutput = link_output;
#if LWIP_NETIF_HOSTNAME
    nif->hostname = APP_WEB_HOSTNAME;
#endif
    return ERR_OK;
}

void eth_netif_init(void)
{
    static bool done;
    if (!done) {
        lwip_init();
        done = true;
    }
}

void eth_netif_start(w5500_t *w, const uint8_t mac[6], const uint8_t ip[4], const uint8_t mask[4],
                     const uint8_t gw[4])
{
    ip4_addr_t a, m, g;
    IP4_ADDR(&a, ip[0], ip[1], ip[2], ip[3]);
    IP4_ADDR(&m, mask[0], mask[1], mask[2], mask[3]);
    IP4_ADDR(&g, gw[0], gw[1], gw[2], gw[3]);
    s_w = w;
    if (!s_added) {
        memcpy(s_nif.hwaddr, mac, ETH_HWADDR_LEN);
        netif_add(&s_nif, &a, &m, &g, NULL, nif_init, netif_input);
        netif_set_default(&s_nif);
        s_added = true;
    } else {
        memcpy(s_nif.hwaddr, mac, ETH_HWADDR_LEN);
        netif_set_addr(&s_nif, &a, &m, &g);
    }
    netif_set_up(&s_nif);
}

void eth_netif_stop(void)
{
    if (s_added) {
        netif_set_link_down(&s_nif);
        netif_set_down(&s_nif);
    }
    s_w = NULL;
}

void eth_netif_set_link(bool up)
{
    if (!s_added) {
        return;
    }
    if (up) {
        netif_set_link_up(&s_nif);
    } else {
        netif_set_link_down(&s_nif);
    }
}

bool eth_netif_poll(void)
{
    bool worked = false;
    if (s_w != NULL && s_added) {
        for (unsigned i = 0; i < FRAMES_PER_POLL; i++) {
            int n = w5500_macraw_recv(s_w, s_frame, sizeof s_frame);
            if (n == 0) {
                break;
            }
            worked = true;
            if (n < 0) {
                s_st.rx_dropped++;
                break;
            }
            struct pbuf *p = pbuf_alloc(PBUF_RAW, (u16_t)n, PBUF_POOL);
            if (p == NULL) {
                s_st.rx_dropped++;
                continue;
            }
            pbuf_take(p, s_frame, (u16_t)n);
            s_st.rx_frames++;
            if (s_nif.input(p, &s_nif) != ERR_OK) {
                pbuf_free(p);
                s_st.rx_dropped++;
            }
        }
    }
    sys_check_timeouts();
    return worked;
}

void eth_netif_get_stats(eth_netif_stats_t *st) { *st = s_st; }

struct netif *eth_netif_get(void) { return s_added ? &s_nif : NULL; }
