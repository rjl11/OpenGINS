#include "wifi_load.h"

#include <string.h>

#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include "pico/cyw43_arch.h"

#define LOAD_PORT     9999u
#define DATAGRAM_LEN  1000u

static wifi_load_status_t s_st;
static struct udp_pcb *s_pcb;
static uint64_t s_next_us;
static uint32_t s_seq;

void wifi_load_set_rate(uint32_t rate) { s_st.rate = rate; }

void wifi_load_poll(uint64_t now_us, bool net_up)
{
    if (!net_up || s_st.rate == 0 || (int64_t)(now_us - s_next_us) < 0) {
        return;
    }
    s_next_us = now_us + (uint64_t)DATAGRAM_LEN * 1000000u / s_st.rate;

    cyw43_arch_lwip_begin();
    if (!s_pcb) {
        s_pcb = udp_new();
        if (s_pcb) {
            ip_set_option(s_pcb, SOF_BROADCAST);
        }
    }
    struct pbuf *p = s_pcb ? pbuf_alloc(PBUF_TRANSPORT, DATAGRAM_LEN, PBUF_RAM) : NULL;
    if (p) {
        uint8_t *d = p->payload;
        memset(d, 0x55, DATAGRAM_LEN);
        memcpy(d, &s_seq, 4);
        s_seq++;
        if (udp_sendto(s_pcb, p, IP_ADDR_BROADCAST, LOAD_PORT) == ERR_OK) {
            s_st.sent++;
        } else {
            s_st.send_errors++;
        }
        pbuf_free(p);
    } else {
        s_st.send_errors++;
    }
    cyw43_arch_lwip_end();
}

void wifi_load_get_status(wifi_load_status_t *s) { *s = s_st; }
