#include "usb_log.h"

#include <string.h>

#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "pico/stdio.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"
#include "pico/time.h"
#include "tusb.h"

#include "field_io.h"
#include "flow_link.h"
#include "log_fan.h"
#include "log_rec.h"
#include "net_console.h"
#include "paogi.h"
#include "rtcm_frame.h"

#define RING_BITS        14 /* 16 KB: about 0.3 s of the full stream (peak seen 7.5 KB) */
#define RING_SIZE        (1u << RING_BITS)
#define ISR_TEXT_SIZE    256u /* printf from an interrupt, until the main loop takes it */
#define OFF_AFTER_US     2000000u /* no host this long: log off              */
#define SEND_MIN_BYTES   1024u    /* send in pieces of at least this ...      */
#define SEND_MAX_WAIT_US 5000u    /* ... or when the oldest byte waited this  */
/* At most one TCP segment to the network console per pass: tcp_output()
 * sends it over the CYW43's SPI in this pass, and 5.7 KB at once made the
 * longest pass 5.8 ms (bench 2026-12-12). About 900 work passes a second
 * still allow far more than the log's 54 kB/s. */
#define NET_PASS_MAX     1460u

/* The two ends of the stream: the USB port and the network console
 * (net_console.h). Each has its own cursor on the ring (log_fan.h), its own
 * command line and its own RTCM framer; the mode is one for both. */
enum { EP_USB = 0, EP_NET = 1, EP_COUNT = 2 };

typedef struct {
    rtcm_frame_t rtcm;
    uint32_t rtcm_fwd, rtcm_other, rtcm_refused;
    unsigned rtcm_last_type;
    uint64_t rtcm_last_us;
    bool cmd_bin; /* the line being read has a non-text byte */
    char *cmd;
    unsigned cmd_n, cmd_cap;
    uint64_t last_send;
} ep_t;

static ep_t s_ep[EP_COUNT];
/* USB's holds "flow " and the hex of the longest link frame (the flow
 * link comes only on USB); the network console's only short commands. */
static char s_cmd_usb[8u + 2u * (FLOW_LINK_HEADER_LEN + FLOW_LINK_MAX_PAYLOAD + FLOW_LINK_CRC_LEN)];
static char s_cmd_net[48];

static uint8_t s_ring[RING_SIZE];
static log_fan_t s_fan;

static bool s_on;
static bool s_host; /* some end is connected: records are kept only then */
static uint32_t s_sent_prev, s_bps;
static uint64_t s_next_sec, s_disc_since;

/* NMEA mode (usb_log.h): the ring carries raw sentences instead of records. */
static bool s_nmea;
static uint32_t s_nmea_lines, s_nmea_dropped;

/* RTCM read from either end. */
#define RTCM_QUIET_US 2000000u /* no "unknown command" this long after a frame */
static eth_rtcm_out_fn s_rtcm_out;

/* ---- ring and sink ------------------------------------------------------ */

static uint32_t sink_space(void *ctx)
{
    (void)ctx;
    return log_fan_space(&s_fan);
}

static void sink_put(void *ctx, const uint8_t *p, uint32_t n)
{
    (void)ctx;
    log_fan_put(&s_fan, p, n);
}

/* The log's sink (log_rec.h): takes records while the log is on and some
 * end is connected; with none there is nothing to keep (and no drops to
 * count). */
static log_sink_t s_sink = { .space = sink_space, .put = sink_put };

static void sink_types(void)
{
    s_sink.types = s_on && s_host ? LOG_TYPES_USB : 0u;
}

/* A START record for one end alone (it joined a running log, or asked for
 * the log again): built through a sink of its own, set aside on its cursor. */
static unsigned s_start_ep;
static uint32_t start_space(void *ctx)
{
    (void)ctx;
    return LOG_FRAME_MAX;
}
static void start_put(void *ctx, const uint8_t *p, uint32_t n)
{
    (void)ctx;
    (void)log_fan_inject(&s_fan, s_start_ep, p, n);
}
static void send_start(unsigned ep)
{
    if (!s_fan.r[ep].active) return;
    log_sink_t one = { .space = start_space, .put = start_put };
    s_start_ep = ep;
    log_rec_start(&one, time_us_64(), (uint32_t)clock_get_hz(clk_sys));
}

/* ---- text: printf for the network console ------------------------------- */

/* While neither the log nor NMEA mode is on, the ring carries the status
 * text (lines mode) for the network console, as well as printf going to
 * USB; what it holds (16 KB) is a new client's history (the boot banner,
 * the last reports). printf from an interrupt (lwIP's callbacks) goes into
 * a small buffer first: the ring belongs to the main loop. */
static char s_isr_text[ISR_TEXT_SIZE];
static volatile uint32_t s_isr_wr;
static uint32_t s_isr_rd, s_isr_dropped;
static bool s_net_text; /* the ring holds text */

static void net_text_out(const char *buf, int len)
{
    if (len <= 0) return;
    if (__get_current_exception() == 0) {
        for (int at = 0; at < len;) {
            uint32_t n = (uint32_t)(len - at);
            if (n > RING_SIZE) n = RING_SIZE;
            log_fan_put(&s_fan, (const uint8_t *)buf + at, n);
            at += (int)n;
        }
        return;
    }
    uint32_t irq = save_and_disable_interrupts();
    uint32_t wr = s_isr_wr;
    for (int i = 0; i < len; i++) {
        if (wr - s_isr_rd >= ISR_TEXT_SIZE) {
            s_isr_dropped += (uint32_t)(len - i);
            break;
        }
        s_isr_text[wr++ & (ISR_TEXT_SIZE - 1u)] = buf[i];
    }
    s_isr_wr = wr;
    restore_interrupts(irq);
}

/* The interrupts' text into the ring (main loop). */
static void isr_text_take(void)
{
    while (s_isr_rd != s_isr_wr) {
        uint32_t wr = s_isr_wr;
        uint32_t off = s_isr_rd & (ISR_TEXT_SIZE - 1u);
        uint32_t n = ISR_TEXT_SIZE - off;
        if (n > wr - s_isr_rd) n = wr - s_isr_rd;
        if (s_net_text) log_fan_put(&s_fan, (const uint8_t *)&s_isr_text[off], n);
        s_isr_rd += n;
    }
}

static stdio_driver_t s_net_driver = {
    .out_chars = net_text_out,
#if PICO_STDIO_ENABLE_CRLF_SUPPORT
    .crlf_enabled = PICO_STDIO_DEFAULT_CRLF,
#endif
};

/* ---- text: printf while the log is on ----------------------------------- */

static void text_out(const char *buf, int len)
{
    if (len > 0) log_rec_text(buf, (uint32_t)len);
}

static stdio_driver_t s_text_driver = {
    .out_chars = text_out,
#if PICO_STDIO_ENABLE_CRLF_SUPPORT
    .crlf_enabled = false,
#endif
};

/* printf on USB and into the ring as text only while neither the log nor
 * NMEA mode is on (the ring holds their stream then). */
static void stdio_ends_apply(void)
{
    bool text = !s_on && !s_nmea;
    stdio_set_driver_enabled(&stdio_usb, text);
    stdio_set_driver_enabled(&s_net_driver, text);
    s_net_text = text;
}

/* printf into TEXT records while some sink takes them (this log, the SD
 * card); stdio on the two ends only while neither this log nor NMEA mode is
 * on. */
void usb_log_text_apply(void)
{
    stdio_set_driver_enabled(&s_text_driver, log_rec_wants(LOG_TEXT));
    stdio_ends_apply();
}

/* ---- connections -------------------------------------------------------- */

static bool ep_connected(unsigned ep)
{
    return ep == EP_USB ? stdio_usb_connected() : net_console_connected();
}

/* Each end's cursor is on while the stream (log or NMEA) runs and the end
 * is connected; one that joins gets the next unit on. */
static void readers_apply(void)
{
    bool stream = s_on || s_nmea;
    s_host = false;
    for (unsigned ep = 0; ep < EP_COUNT; ep++) {
        bool c = ep_connected(ep);
        s_host |= c;
        /* In text mode USB has its own stdio; the ring is the console's. */
        log_fan_set_active(&s_fan, ep, c && (stream || ep == EP_NET));
    }
    sink_types();
}

/* ---- on / off ----------------------------------------------------------- */

static void log_set(bool on, unsigned from)
{
    if (on == s_on) {
        /* "log on" again (field_log.py sends it when it opens the port):
         * a START for that end, so its file begins a session. */
        if (on) send_start(from);
        return;
    }
    if (on) {
        log_fan_reset(&s_fan, false);
        log_rec_sink_reset(&s_sink);
        /* The CDC FIFO can still hold the end of an earlier session that
         * the host closed before reading; it would come out first. */
        tud_cdc_write_clear();
        s_on = true;
        readers_apply();
        log_rec_start(&s_sink, time_us_64(), (uint32_t)clock_get_hz(clk_sys));
        /* printf now goes into TEXT records. */
        usb_log_text_apply();
        printf("[log] on\n");
    } else {
        s_on = false;
        sink_types();
        log_fan_reset(&s_fan, true); /* what was not sent yet is dropped; text or NMEA next */
        readers_apply();
        usb_log_text_apply(); /* stdio on the ends stays off in NMEA mode */
        printf("[log] off (%lu bytes dropped in %lu records)\n", (unsigned long)s_sink.drop_total,
               (unsigned long)s_sink.drop_recs_total);
    }
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* "flow <hex>": a flow-link frame from the Pi on USB (field_io.h). Quiet,
 * at up to 100 lines a second; the status report counts them. */
static void flow_line(const char *hex, uint64_t t)
{
    uint8_t b[FLOW_LINK_HEADER_LEN + FLOW_LINK_MAX_PAYLOAD + FLOW_LINK_CRC_LEN];
    size_t n = 0;
    for (; hex[0] != '\0' && hex[1] != '\0' && n < sizeof b; hex += 2) {
        int hi = hex_nibble(hex[0]), lo = hex_nibble(hex[1]);
        if (hi < 0 || lo < 0) break;
        b[n++] = (uint8_t)(hi << 4 | lo);
    }
    if (hex[0] != '\0') n = 0; /* odd length, junk or too long: counted as bad */
    field_io_usb_flow(b, n, t);
}

void usb_log_set_nmea(bool on)
{
    if (on == s_nmea) return;
    if (on) {
        printf("[nmea] USB and the network console now carry only NMEA; send 'nmea off' for this text\n");
        stdio_flush();
        s_nmea = true;
    } else {
        s_nmea = false;
    }
    if (!s_on) log_fan_reset(&s_fan, true); /* the other mode's bytes */
    readers_apply();
    stdio_ends_apply();
    if (!on) printf("[nmea] off: the status text is back\n");
}

bool usb_log_nmea_on(void) { return s_nmea; }

bool usb_log_nmea(const char *line, size_t len)
{
    if (!s_nmea || s_on || !s_host) return false;
    if (log_fan_space(&s_fan) < len) {
        s_nmea_dropped++;
        return false;
    }
    log_fan_put(&s_fan, (const uint8_t *)line, (uint32_t)len);
    s_nmea_lines++;
    return true;
}

void usb_log_set_rtcm(eth_rtcm_out_fn rtcm_out)
{
    s_rtcm_out = rtcm_out;
}

static void on_rtcm_frame(void *ctx, const uint8_t *f, size_t len)
{
    ep_t *e = ctx;
    e->rtcm_last_us = time_us_64();
    e->rtcm_last_type = rtcm_frame_msg_type(f, len);
    const eth_rtcm_result_t r = s_rtcm_out != NULL ? s_rtcm_out(f, len) : ETH_RTCM_NOT_SELECTED;
    if (r == ETH_RTCM_FORWARDED) {
        e->rtcm_fwd++;
    } else if (r == ETH_RTCM_REFUSED) {
        e->rtcm_refused++;
    } else {
        e->rtcm_other++;
    }
}

static void command(const char *c, uint64_t t, bool quiet, unsigned from)
{
    if (strncmp(c, "flow ", 5) == 0) {
        flow_line(c + 5, t);
    } else if (strcmp(c, "log on") == 0) {
        log_set(true, from);
    } else if (strcmp(c, "log off") == 0) {
        log_set(false, from);
    } else if (strcmp(c, "paogi on") == 0 || strcmp(c, "paogi off") == 0) {
        /* $PAOGI on the tractor platform (paogi.h, main.c). */
        paogi_set_enabled(c[7] == 'n');
        printf("[paogi] %s\n", paogi_enabled() ? "on (sent on the tractor platform only)" : "off");
    } else if (strcmp(c, "nmea on") == 0 || strcmp(c, "nmea off") == 0) {
        /* NMEA mode until the next settings save or reboot. */
        usb_log_set_nmea(c[6] == 'n');
    } else if (c[0] != '\0' && !quiet) {
        printf("[log] unknown command '%s' (log on | log off | paogi on | paogi off | nmea on | nmea off)\n", c);
    }
}

/* Bytes from one end: RTCM frames and command lines, mixed. */
static void take_input(unsigned from, const char *buf, int n)
{
    ep_t *e = &s_ep[from];
    /* RTCM from SW Maps (or any NTRIP client), mixed in with any text commands. */
    rtcm_frame_push(&e->rtcm, (const uint8_t *)buf, (size_t)n, on_rtcm_frame, e);
    for (int i = 0; i < n; i++) {
        char ch = buf[i];
        if (ch == '\r' || ch == '\n') {
            uint64_t t = time_us_64();
            e->cmd[e->cmd_n] = '\0';
            bool quiet = e->cmd_bin || (e->rtcm_last_us != 0 && t - e->rtcm_last_us < RTCM_QUIET_US);
            command(e->cmd, t, quiet, from);
            e->cmd_n = 0;
            e->cmd_bin = false;
        } else {
            if ((uint8_t)ch < 0x20 ? ch != '\t' : (uint8_t)ch > 0x7E) e->cmd_bin = true;
            if (e->cmd_n < e->cmd_cap - 1u) e->cmd[e->cmd_n++] = ch;
        }
    }
}

static bool read_commands(void)
{
    char buf[16];
    bool any = false;
    for (;;) {
        /* Straight from the USB driver: it is taken out of stdio while the
         * log is on, but still reads. */
        int n = stdio_usb.in_chars(buf, sizeof buf);
        if (n <= 0) break;
        any = true;
        take_input(EP_USB, buf, n);
    }
    for (int k = 0; k < 8; k++) {
        char nb[64];
        uint32_t n = net_console_read(nb, sizeof nb);
        if (n == 0) break;
        any = true;
        take_input(EP_NET, nb, (int)n);
    }
    return any;
}

/* ---- sending ------------------------------------------------------------ */

static uint32_t ep_room(unsigned ep)
{
    return ep == EP_USB ? tud_cdc_write_available() : net_console_room();
}

static uint32_t ep_write(unsigned ep, const uint8_t *p, uint32_t n)
{
    if (ep == EP_USB) {
        /* At most what the CDC FIFO takes now, so this never waits. */
        stdio_usb.out_chars((const char *)p, (int)n);
        return n;
    }
    return net_console_write(p, n);
}

/* Each CDC write costs a mutex, a FIFO copy and a USB transfer set-up (a
 * TCP segment on the network), so the ring goes out in pieces, not record
 * by record. */
static bool send(unsigned ep, uint64_t now)
{
    ep_t *e = &s_ep[ep];
    const log_fan_reader_t *r = &s_fan.r[ep];
    uint32_t waiting = log_fan_pending(&s_fan, ep) + (uint32_t)(r->tail_n - r->tail_off);
    if (!r->active || waiting == 0) {
        e->last_send = now;
        return false;
    }
    if (waiting < SEND_MIN_BYTES && now - e->last_send < SEND_MAX_WAIT_US) {
        return false;
    }
    e->last_send = now;
    bool any = false;
    uint32_t budget = ep == EP_NET ? NET_PASS_MAX : UINT32_MAX;
    for (;;) {
        const uint8_t *p;
        uint32_t n = log_fan_peek(&s_fan, ep, &p);
        if (n == 0 || budget == 0) return any;
        uint32_t room = ep_room(ep);
        if (room == 0) return any;
        if (n > room) n = room;
        if (n > budget) n = budget;
        budget -= n;
        uint32_t took = ep_write(ep, p, n);
        if (took == 0) return any;
        log_fan_consume(&s_fan, ep, took);
        any = true;
    }
}

void usb_log_init(void)
{
    log_fan_init(&s_fan, s_ring, RING_SIZE);
    log_fan_reset(&s_fan, true); /* text until the log or NMEA mode */
    log_rec_add_sink(&s_sink);
    for (unsigned ep = 0; ep < EP_COUNT; ep++) rtcm_frame_init(&s_ep[ep].rtcm);
    s_ep[EP_USB].cmd = s_cmd_usb;
    s_ep[EP_USB].cmd_cap = sizeof s_cmd_usb;
    s_ep[EP_NET].cmd = s_cmd_net;
    s_ep[EP_NET].cmd_cap = sizeof s_cmd_net;
    s_net_text = true;
    stdio_set_driver_enabled(&s_net_driver, true);
    s_next_sec = time_us_64() + 1000000u;
}

bool usb_log_poll(uint64_t now)
{
    /* Every 1 ms: the SDK's CDC receive buffer is only 64 bytes, and the
     * "flow <hex>" lines (76 bytes, up to 100 a second) need about 8 kB/s;
     * at 20 ms the host's writes blocked about 30 ms each. A read takes the
     * USB driver's mutex only when something is waiting. */
    static uint64_t s_next_cmd;
    bool worked = false;
    if (now >= s_next_cmd) {
        s_next_cmd = now + 1000u;
        worked = read_commands();
    }

    /* A new network client: the stream from a clean start. */
    if (net_console_take_new()) {
        log_fan_set_active(&s_fan, EP_NET, false);
        readers_apply();
        if (s_on) send_start(EP_NET);
        else if (s_net_text) log_fan_rewind(&s_fan, EP_NET); /* the text history */
        worked = true;
    } else {
        bool was_net = s_fan.r[EP_NET].active;
        readers_apply();
        if (s_on && !was_net && s_fan.r[EP_NET].active) send_start(EP_NET);
    }

    if (s_on) {
        if (s_host) {
            s_disc_since = 0;
        } else if (s_disc_since == 0) {
            s_disc_since = now;
        } else if (now - s_disc_since > OFF_AFTER_US) {
            log_set(false, EP_USB);
            return true;
        }
    }
    isr_text_take();
    if ((s_on || s_nmea) && stdio_usb_connected()) worked |= send(EP_USB, now);
    if (net_console_connected()) worked |= send(EP_NET, now);
    if (now >= s_next_sec) {
        uint32_t sent = s_fan.r[EP_USB].sent;
        s_bps = sent - s_sent_prev;
        s_sent_prev = sent;
        s_next_sec += 1000000u;
    }
    return worked;
}

bool usb_log_on(void) { return s_on; }

void usb_log_status(usb_log_status_t *out, uint64_t now)
{
    const ep_t *e = &s_ep[EP_USB];
    out->on = s_on;
    out->nmea_on = s_nmea;
    out->nmea_lines = s_nmea_lines;
    out->nmea_dropped = s_nmea_dropped;
    out->rtcm_frames = e->rtcm.frames;
    out->rtcm_crc_errors = e->rtcm.crc_errors;
    out->rtcm_forwarded = e->rtcm_fwd;
    out->rtcm_dropped = e->rtcm_other;
    out->rtcm_refused = e->rtcm_refused;
    out->rtcm_last_type = e->rtcm_last_type;
    if (e->rtcm_last_us == 0) {
        out->rtcm_age_ms = -1;
    } else {
        uint64_t ms = now > e->rtcm_last_us ? (now - e->rtcm_last_us) / 1000u : 0u;
        out->rtcm_age_ms = ms > INT32_MAX ? INT32_MAX : (int32_t)ms;
    }
    out->bytes_per_s = s_bps;
    out->dropped_bytes = s_sink.drop_total;
    out->dropped_recs = s_sink.drop_recs_total;
    out->ring_max = s_fan.used_max;
}

void usb_log_net_status(usb_log_net_status_t *out)
{
    const ep_t *e = &s_ep[EP_NET];
    out->stream_skipped_bytes = s_fan.r[EP_NET].skip_bytes;
    out->stream_skipped_units = s_fan.r[EP_NET].skip_units;
    out->text_dropped = s_isr_dropped;
    out->rtcm_frames = e->rtcm.frames;
    out->rtcm_crc_errors = e->rtcm.crc_errors;
    out->rtcm_forwarded = e->rtcm_fwd;
    out->rtcm_dropped = e->rtcm_other;
    out->rtcm_refused = e->rtcm_refused;
}
