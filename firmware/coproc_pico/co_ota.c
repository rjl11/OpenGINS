#include "co_ota.h"

#include <stdio.h>
#include <string.h>

#include "link_msg.h"
#include "pico/time.h"
#include "web/web_coproc.h"

#define MAIN_URI        "/update"
#define FIFO_BYTES      12288u /* one TCP window and a segment, as ota.c */
#define STALL_US        30000000u
#define REPLY_MAX       200u

typedef enum { ST_IDLE, ST_FWD, ST_WAIT, ST_DRAIN } st_t;

/* lwIP context writes these, the main loop reads them. */
static void *volatile s_conn;
static volatile uint32_t s_len, s_head, s_rx;
static volatile bool s_begin_due, s_finished, s_overflow;
static volatile bool s_link_ok;
static uint8_t s_fifo[FIFO_BYTES];

static uint32_t s_tail;       /* main loop */
static uint32_t s_acked;      /* window handed back to httpd */
static uint64_t s_begin_at;
static st_t s_st = ST_IDLE;
static uint64_t s_progress_at;
static char s_reply[REPLY_MAX];
static size_t s_reply_len;
static bool s_reply_have;
static co_ota_status_t s_stat;

static inline void barrier(void) { __asm volatile("dmb" ::: "memory"); }

/* ---- lwIP context -------------------------------------------------------- */

static bool fwd_begin(void *conn, int content_len)
{
    if (s_conn != NULL || s_st != ST_IDLE || s_finished || !s_link_ok || content_len <= 0) {
        return false;
    }
    s_len = (uint32_t)content_len;
    s_head = 0;
    s_rx = 0;
    s_overflow = false;
    s_conn = conn;
    s_begin_due = true;
    return true;
}

static void fwd_data(void *conn, const void *d, size_t n)
{
    if (conn != s_conn) {
        return;
    }
    s_rx += (uint32_t)n;
    uint32_t head = s_head;
    if (FIFO_BYTES - (head - s_tail) < n) {
        s_overflow = true;
        return;
    }
    const uint8_t *p = d;
    for (size_t i = 0; i < n; i++) {
        s_fifo[(head + i) % FIFO_BYTES] = p[i];
    }
    barrier();
    s_head = head + (uint32_t)n;
}

static void fwd_finished(void *conn)
{
    if (conn == s_conn) {
        s_finished = true;
    }
}

static const web_upload_fwd_t k_fwd = { fwd_begin, fwd_data, fwd_finished };

/* ---- main loop ----------------------------------------------------------- */

static void set_reply(const char *json)
{
    snprintf(s_reply, sizeof s_reply, "%s", json);
    s_reply_len = strlen(s_reply);
    s_reply_have = true;
}

/* Done with the upload: the reply goes to the browser once httpd has
 * finished with it (web_post_reply() needs the POST to be waiting). */
static void end_upload(void)
{
    s_conn = NULL;
    s_finished = false;
    s_begin_due = false;
    s_begin_at = 0;
    s_st = ST_IDLE;
}

/* Stop passing it on: the rest of the body is read and dropped, and the
 * reply waits for httpd's finished. */
static void drain(link_t *l, const char *why)
{
    if (why) {
        set_reply(why);
        s_stat.failures++;
    }
    if (l && link_ready(l)) {
        link_send(l, LINK_ST_CONTROL, LINK_MSG_OTA_END, NULL, 0); /* abort on the main unit */
    }
    s_st = ST_DRAIN;
}

void co_ota_init(void) { web_set_upload_fwd(MAIN_URI, &k_fwd); }

void co_ota_on_msg(const link_msg_t *m)
{
    if (m->type != LINK_MSG_OTA_END || m->len == 0) {
        return;
    }
    size_t n = m->len < REPLY_MAX - 1u ? m->len : REPLY_MAX - 1u;
    memcpy(s_reply, m->data, n);
    s_reply[n] = 0;
    s_reply_len = n;
    s_reply_have = true;
    if (s_st == ST_FWD) {
        s_st = ST_DRAIN; /* refused or failed early: drop the rest */
    }
}

void co_ota_on_peer_new(void)
{
    if (s_st == ST_FWD || s_st == ST_WAIT) {
        drain(NULL, "{\"ok\":false,\"error\":\"the main unit restarted during the update\"}");
    }
}

bool co_ota_poll(link_t *l, uint64_t now)
{
    s_link_ok = link_ready(l);
    if (s_conn == NULL && s_st == ST_IDLE) {
        return false;
    }
    bool worked = false;
    if (s_st == ST_IDLE && s_begin_due) {
        uint32_t len = s_len;
        if (s_begin_at == 0) {
            s_begin_at = now;
            s_acked = 0;
        }
        if (!link_ready(l) || !link_send(l, LINK_ST_CONTROL, LINK_MSG_OTA_BEGIN, &len, 4)) {
            if (now - s_begin_at > 5000000u) {
                s_begin_due = false;
                drain(NULL, "{\"ok\":false,\"error\":\"no link to the main unit\"}");
            }
            return false; /* next pass */
        }
        s_begin_due = false;
        s_tail = 0;
        s_reply_have = false;
        s_progress_at = now;
        s_stat.forwarded = 0;
        s_stat.length = len;
        s_stat.uploads++;
        s_st = ST_FWD;
        printf("[co] passing a %lu byte update on to the main unit\n", (unsigned long)len);
    }
    if (s_overflow && s_st == ST_FWD) {
        drain(l, "{\"ok\":false,\"error\":\"coprocessor: receive buffer overflow\"}");
    }
    uint32_t head = s_head;
    barrier();
    if (s_st == ST_FWD) {
        /* As much as the main unit's FIFO has room for. */
        uint32_t sent = 0;
        for (int i = 0; i < 8 && head != s_tail; i++) {
            uint32_t room = link_send_room(l, LINK_ST_OTA);
            uint32_t avail = head - s_tail;
            uint32_t at = s_tail % FIFO_BYTES;
            uint32_t n = avail;
            if (n > FIFO_BYTES - at) n = FIFO_BYTES - at;
            if (n > room) n = room;
            if (n > LINK_MSG_MAX) n = LINK_MSG_MAX;
            if (n == 0 || !link_send(l, LINK_ST_OTA, LINK_MSG_OTA_DATA, s_fifo + at, (uint16_t)n)) {
                break;
            }
            s_tail += n;
            sent += n;
        }
        if (sent > 0) {
            s_stat.forwarded += sent;
            s_progress_at = now;
            s_acked += sent;
            web_upload_recved(s_conn, sent); /* may finish the POST from inside */
            worked = true;
        }
        if (s_stat.forwarded == s_len) {
            s_st = ST_WAIT;
            s_progress_at = now;
        } else if (s_finished) {
            /* The browser went away before the whole body. */
            drain(l, "{\"ok\":false,\"error\":\"upload closed early\"}");
        } else if (now - s_progress_at > STALL_US) {
            drain(l, "{\"ok\":false,\"error\":\"the main unit stopped taking the update\"}");
        }
    }
    if (s_st == ST_DRAIN) {
        /* Everything received is dropped and its window handed back. */
        s_tail = head;
        uint32_t rx = s_rx;
        if (rx > s_acked && s_conn != NULL) {
            uint32_t n = rx - s_acked;
            s_acked = rx;
            web_upload_recved(s_conn, n);
            worked = true;
        }
    }
    if (s_st == ST_WAIT && !s_reply_have && now - s_progress_at > STALL_US) {
        set_reply("{\"ok\":false,\"error\":\"no result from the main unit\"}");
        s_stat.failures++;
    }
    /* The reply, once both it and httpd's finished are in. */
    if ((s_st == ST_WAIT || s_st == ST_DRAIN) && s_finished && s_reply_have) {
        web_post_reply(s_reply, s_reply_len);
        printf("[co] update for the main unit: %s\n", s_reply);
        end_upload();
        worked = true;
    }
    return worked;
}

void co_ota_get_status(co_ota_status_t *s)
{
    *s = s_stat;
    s->busy = s_st != ST_IDLE;
}
