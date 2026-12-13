#include "ota_link.h"

#include <stdio.h>
#include <string.h>

#include "link_main.h"
#include "link_msg.h"
#include "ota.h"
#include "pico/time.h"

#define REPLY_MAX 200u

static uint8_t s_token;        /* the "connection" ota.c sees */
static bool s_open;
static char s_reply[REPLY_MAX];
static uint16_t s_reply_len;   /* 0: none waiting to go */

static void set_reply(const char *json, size_t n)
{
    if (n > sizeof s_reply) {
        n = sizeof s_reply;
    }
    memcpy(s_reply, json, n);
    s_reply_len = (uint16_t)n;
}

/* ota.c's window: the bytes are already here (the credit paced them); on
 * the last one the result goes back. */
static void on_ack(void *conn, uint32_t n, bool final)
{
    (void)n;
    if (!final || conn != &s_token) {
        return;
    }
    char out[REPLY_MAX];
    size_t len = 0;
    if (ota_post_finished(&s_token, out, sizeof out, &len)) {
        set_reply(out, len);
    }
    s_open = false;
}

/* The coprocessor answered on the link this boot: the buy may go ahead. */
static bool peer_seen(void)
{
    link_t *l = link_main_link();
    return link_peer_hello(l) != NULL && link_peer_up(l, time_us_64());
}

void ota_link_init(void)
{
    ota_set_ack(on_ack);
    ota_set_buy_gate(peer_seen);
}

static void close_open(void)
{
    if (s_open) {
        char out[REPLY_MAX];
        size_t len;
        ota_post_finished(&s_token, out, sizeof out, &len); /* not final: dropped */
        s_open = false;
    }
}

void ota_link_on_msg(const link_msg_t *m)
{
    switch (m->type) {
    case LINK_MSG_OTA_BEGIN: {
        uint32_t len;
        if (m->len != 4) {
            break;
        }
        memcpy(&len, m->data, 4);
        close_open();
        s_reply_len = 0;
        if (ota_post_begin(&s_token, (int)len)) {
            s_open = true;
        } else {
            char out[REPLY_MAX];
            int n = snprintf(out, sizeof out, "{\"ok\":false,\"error\":\"main unit: %s\"}", ota_error());
            set_reply(out, n < 0 ? 0 : (size_t)n < sizeof out ? (size_t)n : sizeof out - 1u);
        }
        break;
    }
    case LINK_MSG_OTA_DATA:
        if (s_open) {
            ota_post_data(&s_token, m->data, m->len);
        }
        break;
    case LINK_MSG_OTA_END:
        close_open(); /* the coprocessor gave up (browser gone, timeout) */
        s_reply_len = 0;
        break;
    default:
        break;
    }
}

void ota_link_on_peer_new(void)
{
    close_open();
    s_reply_len = 0;
}

void ota_link_poll(link_t *l)
{
    link_set_rx_room(l, LINK_ST_OTA, ota_rx_room());
    if (s_reply_len > 0 && link_ready(l) &&
        link_send(l, LINK_ST_CONTROL, LINK_MSG_OTA_END, s_reply, s_reply_len)) {
        s_reply_len = 0;
    }
}
