/*
 * net_console.h on the main unit of the split (APP_ROLE=main,
 * plans/coprocessor-split.md, Phase 3): the TCP server runs on the
 * coprocessor (app/net_console.c built there), its bytes cross on the
 * CONSOLE stream. Both directions are credit-paced: what the client sends
 * by this board's receive ring, what goes to the client by the
 * coprocessor's TCP room, so usb_log.c sees the same room and back-pressure
 * as with a local server. The settings reach the coprocessor whole
 * (svc_link.c); net_console_apply() has nothing to do here.
 */
#include <string.h>

#include "link_main.h"
#include "link_msg.h"
#include "net_console.h"
#include "pico/time.h"
#include "svc_link.h"

#define RX_RING 1024u /* power of two; the link's credit, so typing and pastes are only paced */
#define STATUS_MAX_AGE_US 3000000u

static uint8_t s_rx[RX_RING];
static uint32_t s_rx_head, s_rx_tail; /* free running */
static bool s_new;
static link_console_status_t s_cs;
static uint64_t s_cs_at;
static bool s_cs_have;
static uint32_t s_out, s_in;

static bool fresh(void) { return s_cs_have && time_us_64() - s_cs_at < STATUS_MAX_AGE_US; }

void console_link_on_msg(const link_msg_t *m)
{
    switch (m->type) {
    case LINK_MSG_CONSOLE:
        for (uint16_t i = 0; i < m->len && s_rx_head - s_rx_tail < RX_RING; i++) {
            s_rx[s_rx_head++ & (RX_RING - 1u)] = m->data[i];
        }
        s_in += m->len;
        break;
    case LINK_MSG_CONSOLE_NEW:
        s_new = true;
        break;
    case LINK_MSG_CONSOLE_STATUS:
        if (m->len == sizeof s_cs) {
            memcpy(&s_cs, m->data, sizeof s_cs);
            s_cs.via[sizeof s_cs.via - 1u] = 0;
            s_cs_at = m->rx_us;
            s_cs_have = true;
        }
        break;
    default:
        break;
    }
}

void console_link_on_peer_new(void)
{
    s_rx_head = s_rx_tail = 0;
    s_new = false;
    s_cs_have = false;
}

void console_link_poll(link_t *l)
{
    link_set_rx_room(l, LINK_ST_CONSOLE, RX_RING - (s_rx_head - s_rx_tail));
}

void net_console_init(bool lwip) { (void)lwip; }

void net_console_apply(const settings_t *s) { (void)s; }

bool net_console_poll(uint64_t now)
{
    (void)now;
    return false;
}

bool net_console_connected(void) { return fresh() && s_cs.connected; }

bool net_console_take_new(void)
{
    bool n = s_new;
    s_new = false;
    return n;
}

uint32_t net_console_room(void)
{
    link_t *l = link_main_link();
    return net_console_connected() && link_ready(l) ? link_send_room(l, LINK_ST_CONSOLE) : 0;
}

uint32_t net_console_write(const void *data, uint32_t len)
{
    link_t *l = link_main_link();
    if (!net_console_connected() || !link_ready(l)) {
        return 0;
    }
    const uint8_t *p = data;
    uint32_t done = 0;
    while (done < len) {
        uint32_t n = len - done < LINK_MSG_MAX ? len - done : LINK_MSG_MAX;
        if (!link_send(l, LINK_ST_CONSOLE, LINK_MSG_CONSOLE, p + done, (uint16_t)n)) {
            break;
        }
        done += n;
    }
    s_out += done;
    return done;
}

uint32_t net_console_read(void *buf, uint32_t cap)
{
    uint8_t *b = buf;
    uint32_t n = 0;
    while (n < cap && s_rx_tail != s_rx_head) {
        b[n++] = s_rx[s_rx_tail++ & (RX_RING - 1u)];
    }
    return n;
}

void net_console_status(net_console_status_t *out, uint64_t now)
{
    (void)now;
    memset(out, 0, sizeof *out);
    out->via = "";
    if (!fresh()) {
        return;
    }
    out->enabled = s_cs.enabled;
    out->port = s_cs.port;
    out->lwip = s_cs.lwip;
    out->connected = s_cs.connected;
    out->via = s_cs.via;
    memcpy(out->peer, s_cs.peer, 4);
    out->peer_port = s_cs.peer_port;
    out->connected_s = s_cs.connected_s;
    out->clients = s_cs.clients;
    out->replaced = s_cs.replaced;
    out->bytes_out = s_cs.bytes_out;
    out->bytes_in = s_cs.bytes_in;
    out->out_per_s = s_cs.out_per_s;
}
