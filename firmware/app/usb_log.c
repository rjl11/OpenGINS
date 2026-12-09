#include "usb_log.h"

#include <string.h>

#include "hardware/clocks.h"
#include "pico/stdio.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"
#include "pico/time.h"
#include "tusb.h"

#include "field_io.h"
#include "flow_link.h"
#include "log_rec.h"
#include "paogi.h"
#include "rtcm_frame.h"

#define RING_BITS        14 /* 16 KB: about 0.3 s of the full stream (peak seen 7.5 KB) */
#define RING_SIZE        (1u << RING_BITS)
#define OFF_AFTER_US     2000000u /* DTR down this long: log off             */
#define SEND_MIN_BYTES   1024u    /* send in pieces of at least this ...      */
#define SEND_MAX_WAIT_US 5000u    /* ... or when the oldest byte waited this  */

static uint8_t s_ring[RING_SIZE];
static uint32_t s_wr, s_rd; /* free-running */

static bool s_on;
static bool s_host; /* DTR up: a host is reading; records are kept only then */
static uint32_t s_ring_max;
static uint32_t s_sent, s_sent_prev, s_bps;
static uint64_t s_next_sec, s_disc_since, s_last_send;

/* NMEA mode (usb_log.h): the ring carries raw sentences instead of records. */
static bool s_nmea;
static uint32_t s_nmea_lines, s_nmea_dropped;

/* RTCM read from the port. */
#define RTCM_QUIET_US 2000000u /* no "unknown command" this long after a frame */
static eth_rtcm_out_fn s_rtcm_out;
static rtcm_frame_t s_rtcm;
static uint32_t s_rtcm_fwd, s_rtcm_other, s_rtcm_refused;
static unsigned s_rtcm_last_type;
static uint64_t s_rtcm_last_us;
static bool s_cmd_bin; /* the line being read has a non-text byte */

/* Holds "flow " and the hex of the longest link frame. */
static char s_cmd[8u + 2u * (FLOW_LINK_HEADER_LEN + FLOW_LINK_MAX_PAYLOAD + FLOW_LINK_CRC_LEN)];
static unsigned s_cmd_n;

/* ---- ring and sink ------------------------------------------------------ */

static uint32_t ring_used(void) { return s_wr - s_rd; }

static void ring_put(const uint8_t *p, uint32_t n)
{
    uint32_t off = s_wr & (RING_SIZE - 1u);
    uint32_t first = RING_SIZE - off < n ? RING_SIZE - off : n;
    memcpy(&s_ring[off], p, first);
    memcpy(s_ring, p + first, n - first);
    s_wr += n;
    if (ring_used() > s_ring_max) {
        s_ring_max = ring_used();
    }
}

static uint32_t sink_space(void *ctx)
{
    (void)ctx;
    return RING_SIZE - ring_used();
}

static void sink_put(void *ctx, const uint8_t *p, uint32_t n)
{
    (void)ctx;
    ring_put(p, n);
}

/* The log's sink (log_rec.h): takes records while the log is on and a host
 * has DTR up; with no host there is nothing to keep (and no drops to count). */
static log_sink_t s_sink = { .space = sink_space, .put = sink_put };

static void sink_types(void)
{
    s_sink.types = s_on && s_host ? LOG_TYPES_USB : 0u;
}

/* printf on the USB port only while neither the log nor NMEA mode is on. */
static void stdio_usb_apply(void)
{
    stdio_set_driver_enabled(&stdio_usb, !s_on && !s_nmea);
}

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

/* printf into TEXT records while some sink takes them (this log, the SD
 * card); stdio on USB only while neither this log nor NMEA mode is on. */
void usb_log_text_apply(void)
{
    stdio_set_driver_enabled(&s_text_driver, log_rec_wants(LOG_TEXT));
    stdio_usb_apply();
}

/* ---- on / off ----------------------------------------------------------- */

static void log_set(bool on)
{
    if (on == s_on) {
        return;
    }
    if (on) {
        s_wr = s_rd = 0;
        log_rec_sink_reset(&s_sink);
        s_ring_max = 0;
        s_host = true;
        /* The CDC FIFO can still hold the end of an earlier session that
         * the host closed before reading; it would come out first. */
        tud_cdc_write_clear();
        s_on = true;
        sink_types();
        log_rec_start(&s_sink, time_us_64(), (uint32_t)clock_get_hz(clk_sys));
        /* printf now goes into TEXT records. */
        usb_log_text_apply();
        printf("[log] on\n");
    } else {
        s_on = false;
        sink_types();
        s_wr = s_rd = 0; /* what was not sent yet is dropped */
        usb_log_text_apply(); /* stdio on USB stays off in NMEA mode */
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
        printf("[nmea] USB now carries only NMEA; send 'nmea off' for this text\n");
        stdio_flush();
        s_nmea = true;
    } else {
        s_nmea = false;
    }
    if (!s_on) s_wr = s_rd = 0; /* the other mode's bytes */
    stdio_usb_apply();
    if (!on) printf("[nmea] off: the status text is back on USB\n");
}

bool usb_log_nmea_on(void) { return s_nmea; }

bool usb_log_nmea(const char *line, size_t len)
{
    if (!s_nmea || s_on || !stdio_usb_connected()) return false;
    if (RING_SIZE - ring_used() < len) {
        s_nmea_dropped++;
        return false;
    }
    ring_put((const uint8_t *)line, (uint32_t)len);
    s_nmea_lines++;
    return true;
}

void usb_log_set_rtcm(eth_rtcm_out_fn rtcm_out)
{
    s_rtcm_out = rtcm_out;
}

static void on_rtcm_frame(void *ctx, const uint8_t *f, size_t len)
{
    (void)ctx;
    s_rtcm_last_us = time_us_64();
    s_rtcm_last_type = rtcm_frame_msg_type(f, len);
    const eth_rtcm_result_t r = s_rtcm_out != NULL ? s_rtcm_out(f, len) : ETH_RTCM_NOT_SELECTED;
    if (r == ETH_RTCM_FORWARDED) {
        s_rtcm_fwd++;
    } else if (r == ETH_RTCM_REFUSED) {
        s_rtcm_refused++;
    } else {
        s_rtcm_other++;
    }
}

static void command(const char *c, uint64_t t, bool quiet)
{
    if (strncmp(c, "flow ", 5) == 0) {
        flow_line(c + 5, t);
    } else if (strcmp(c, "log on") == 0) {
        log_set(true);
    } else if (strcmp(c, "log off") == 0) {
        log_set(false);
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

static bool read_commands(void)
{
    char buf[16];
    bool any = false;
    for (;;) {
        /* Straight from the USB driver: it is taken out of stdio while the
         * log is on, but still reads. */
        int n = stdio_usb.in_chars(buf, sizeof buf);
        if (n <= 0) {
            return any;
        }
        any = true;
        /* RTCM from SW Maps, mixed in with any text commands. */
        rtcm_frame_push(&s_rtcm, (const uint8_t *)buf, (size_t)n, on_rtcm_frame, NULL);
        for (int i = 0; i < n; i++) {
            char ch = buf[i];
            if (ch == '\r' || ch == '\n') {
                uint64_t t = time_us_64();
                s_cmd[s_cmd_n] = '\0';
                bool quiet = s_cmd_bin || (s_rtcm_last_us != 0 && t - s_rtcm_last_us < RTCM_QUIET_US);
                command(s_cmd, t, quiet);
                s_cmd_n = 0;
                s_cmd_bin = false;
            } else {
                if ((uint8_t)ch < 0x20 ? ch != '\t' : (uint8_t)ch > 0x7E) s_cmd_bin = true;
                if (s_cmd_n < sizeof s_cmd - 1u) s_cmd[s_cmd_n++] = ch;
            }
        }
    }
}

/* ---- sending ------------------------------------------------------------ */

/* Each CDC write costs a mutex, a FIFO copy and a USB transfer set-up, so
 * the ring goes out in pieces, not record by record. */
static bool send(uint64_t now)
{
    if ((!s_on && !s_nmea) || ring_used() == 0) {
        s_last_send = now;
        return false;
    }
    if (ring_used() < SEND_MIN_BYTES && now - s_last_send < SEND_MAX_WAIT_US) {
        return false;
    }
    s_last_send = now;
    if (!stdio_usb_connected()) {
        return false;
    }
    bool any = false;
    for (;;) {
        uint32_t used = ring_used();
        uint32_t avail = tud_cdc_write_available();
        if (used == 0 || avail == 0) {
            return any;
        }
        uint32_t off = s_rd & (RING_SIZE - 1u);
        uint32_t n = RING_SIZE - off; /* contiguous */
        if (n > used) n = used;
        if (n > avail) n = avail;
        /* At most what the CDC FIFO takes now, so this never waits. */
        stdio_usb.out_chars((const char *)&s_ring[off], (int)n);
        s_rd += n;
        s_sent += n;
        any = true;
    }
}

void usb_log_init(void)
{
    log_rec_add_sink(&s_sink);
    rtcm_frame_init(&s_rtcm);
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
    if (s_on) {
        s_host = stdio_usb_connected();
        sink_types();
        if (s_host) {
            s_disc_since = 0;
        } else if (s_disc_since == 0) {
            s_disc_since = now;
        } else if (now - s_disc_since > OFF_AFTER_US) {
            log_set(false);
            return true;
        }
        worked |= send(now);
    } else if (s_nmea) {
        worked |= send(now);
    }
    if (now >= s_next_sec) {
        s_bps = s_sent - s_sent_prev;
        s_sent_prev = s_sent;
        s_next_sec += 1000000u;
    }
    return worked;
}

bool usb_log_on(void) { return s_on; }

void usb_log_status(usb_log_status_t *out, uint64_t now)
{
    out->on = s_on;
    out->nmea_on = s_nmea;
    out->nmea_lines = s_nmea_lines;
    out->nmea_dropped = s_nmea_dropped;
    out->rtcm_frames = s_rtcm.frames;
    out->rtcm_crc_errors = s_rtcm.crc_errors;
    out->rtcm_forwarded = s_rtcm_fwd;
    out->rtcm_dropped = s_rtcm_other;
    out->rtcm_refused = s_rtcm_refused;
    out->rtcm_last_type = s_rtcm_last_type;
    if (s_rtcm_last_us == 0) {
        out->rtcm_age_ms = -1;
    } else {
        uint64_t ms = now > s_rtcm_last_us ? (now - s_rtcm_last_us) / 1000u : 0u;
        out->rtcm_age_ms = ms > INT32_MAX ? INT32_MAX : (int32_t)ms;
    }
    out->bytes_per_s = s_bps;
    out->dropped_bytes = s_sink.drop_total;
    out->dropped_recs = s_sink.drop_recs_total;
    out->ring_max = s_ring_max;
}
