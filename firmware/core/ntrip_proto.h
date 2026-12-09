/*
 * NTRIP client protocol (plans/ntrip-client.md): the request, the caster's
 * reply, the body, retries and timeouts, after AgOpenWeb's client
 * (Shared/AgOpenWeb.Services/Ntrip*, develop a5387de09). Platform-free: the
 * transport (connect, send, close) is the caller's, through ntrip_io_t, and
 * received bytes come in through ntrip_rx(), which may take only part of
 * them (backpressure: the rest stays in the transport, unacknowledged).
 *
 * One session at a time. Drive it with ntrip_tick() every main-loop pass,
 * and ntrip_on_connected() / ntrip_on_closed() / ntrip_rx() as the transport
 * reports. ntrip_note_frame() for each whole RTCM frame the caller framed
 * from the body tells "nothing came" from "it stopped" and resets the
 * backoff.
 *
 * No hardware calls: host-tested in firmware/tools/test_ntrip.c.
 */
#ifndef NTRIP_PROTO_H
#define NTRIP_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NTRIP_HOST_MAX   63u
#define NTRIP_MOUNT_MAX  47u
#define NTRIP_USER_MAX   47u
#define NTRIP_PASS_MAX   47u
#define NTRIP_HDR_MAX    1024u /* a reply header longer than this is not understood */
#define NTRIP_REQ_MAX    768u
#define NTRIP_GGA_MAX    96u

/* Seconds. */
#define NTRIP_CONNECT_S  10u   /* resolve and connect                       */
#define NTRIP_HEADER_S   15u   /* send the request and read the reply header */
#define NTRIP_NODATA_S   10u   /* an accepted stream silent this long is lost */
#define NTRIP_ICY_GRACE_MS 250u /* an "ICY 200 OK" line alone is the whole header after this */

typedef enum {
    NTRIP_ST_OFF = 0,      /* not configured or switched off                 */
    NTRIP_ST_NO_NET,       /* waiting for a network                          */
    NTRIP_ST_CONNECTING,   /* resolving and connecting                       */
    NTRIP_ST_HEADER,       /* request sent, reading the reply                */
    NTRIP_ST_STREAM,       /* accepted (raw TCP: connected), body flowing    */
    NTRIP_ST_WAIT,         /* failed; the next attempt at retry_at_us        */
    NTRIP_ST_GAVE_UP,      /* login or mount point refused: until reconfigured */
} ntrip_state_t;

typedef enum {
    NTRIP_CAT_NONE = 0,    /* no failure yet                                 */
    NTRIP_CAT_ACCEPTED,
    NTRIP_CAT_NO_NETWORK,
    NTRIP_CAT_UNREACHABLE, /* no answer, refused, closed without a reply      */
    NTRIP_CAT_LOGIN,       /* final */
    NTRIP_CAT_MOUNT,       /* final */
    NTRIP_CAT_BUSY,
    NTRIP_CAT_NO_CORR,     /* accepted, but no RTCM came                     */
    NTRIP_CAT_LOST,        /* RTCM was coming and stopped                    */
    NTRIP_CAT_NOT_UNDERSTOOD,
} ntrip_cat_t;

/* Why the transport closed or failed (ntrip_on_closed()). */
typedef enum {
    NTRIP_NET_CLOSED = 0,  /* the caster closed the connection               */
    NTRIP_NET_DNS,         /* the name did not resolve                       */
    NTRIP_NET_REFUSED,
    NTRIP_NET_RESET,       /* reset or aborted                               */
    NTRIP_NET_TIMEOUT,
    NTRIP_NET_ERROR,       /* anything else (no memory, no route)            */
} ntrip_net_err_t;

typedef struct {
    char     host[NTRIP_HOST_MAX + 1];
    uint16_t port;
    char     mount[NTRIP_MOUNT_MAX + 1];
    char     user[NTRIP_USER_MAX + 1];
    char     pass[NTRIP_PASS_MAX + 1];
    bool     raw_tcp;      /* a plain TCP stream: no request, no header      */
    uint16_t gga_s;        /* GGA to the caster every this many s, 0 = never */
    const char *agent;     /* User-Agent after "NTRIP ", e.g. "OpenGINS/v1"  */
} ntrip_cfg_t;

typedef struct {
    void *ctx;
    /* Start resolving host and connecting; the result comes back as
     * ntrip_on_connected() or ntrip_on_closed(). False = could not start
     * (reported as a failure at once). */
    bool (*connect)(void *ctx, const char *host, uint16_t port);
    /* Queue bytes on the open connection. False = not sent. */
    bool (*send)(void *ctx, const void *data, size_t len);
    /* Close the connection silently (no ntrip_on_closed() for it). */
    void (*close)(void *ctx);
    /* The body (chunking removed): returns how many bytes it took, up to len.
     * Less = no room now; the rest is offered again later. */
    size_t (*body)(void *ctx, const uint8_t *data, size_t len);
    /* A complete GGA sentence without CR LF into out, or false while there is
     * no position. NULL = never. */
    bool (*gga)(void *ctx, char *out, size_t cap);
} ntrip_io_t;

/* HTTP chunked transfer decoding (ChunkedDecoder). */
typedef struct {
    uint8_t  st;
    bool     size_seen;
    bool     broken;       /* not chunked after all: passed through as it comes */
    uint32_t remaining;
} ntrip_chunk_t;

typedef struct {
    ntrip_state_t state;
    ntrip_cat_t   last_cat;      /* the last failure, NTRIP_CAT_NONE if none   */
    char     message[160];       /* about it, for the status                    */
    char     first_line[64];     /* the caster's first reply line               */
    uint8_t  version;            /* 2 or 1 for this attempt; 0 in raw TCP mode  */
    bool     chunked;
    uint32_t attempts;           /* failed in a row; 0 once RTCM flows          */
    uint32_t connects;           /* attempts started                            */
    uint32_t streams;            /* streams accepted                            */
    uint32_t frames;             /* RTCM frames noted this stream               */
    uint64_t bytes;              /* body bytes taken this stream                */
    uint64_t t_last_data_us;     /* last byte received this stream              */
    uint64_t retry_at_us;        /* WAIT                                        */
    uint32_t gga_sent;
} ntrip_status_t;

typedef struct {
    ntrip_cfg_t   cfg;
    ntrip_io_t    io;
    ntrip_status_t st;
    bool     on;
    bool     net_up;
    uint8_t  version_ok;         /* the version that delivered, 0 = unknown     */
    bool     v1_retry;           /* this attempt is the 1.0 retry               */
    uint64_t t_state_us;         /* when the state was entered                  */
    uint64_t t_hdr_us;           /* last header byte                            */
    uint64_t t_gga_us;
    ntrip_chunk_t chunk;
    uint16_t hdr_n;              /* header bytes held                           */
    uint16_t body_off, body_n;   /* body bytes that came with the header        */
    char     hdr[NTRIP_HDR_MAX + 1];
    char     req[NTRIP_REQ_MAX];
} ntrip_t;

void ntrip_init(ntrip_t *s, const ntrip_io_t *io);

/* New settings (a copy is kept). on = false stops the session. A changed
 * configuration starts over: a session that gave up tries again. */
void ntrip_configure(ntrip_t *s, const ntrip_cfg_t *cfg, bool on, uint64_t now);

/* Whether a network that can reach the caster is up. Going down closes the
 * session (NO_NET); coming back starts an attempt at once. */
void ntrip_set_net(ntrip_t *s, bool up, uint64_t now);

/* Every main-loop pass: timeouts, retries, GGA. */
void ntrip_tick(ntrip_t *s, uint64_t now);

void ntrip_on_connected(ntrip_t *s, uint64_t now);
void ntrip_on_closed(ntrip_t *s, ntrip_net_err_t why, uint64_t now);

/* Bytes from the connection. Returns how many were taken; the rest stays in
 * the transport and is offered again (the body could not take it). */
size_t ntrip_rx(ntrip_t *s, const uint8_t *data, size_t len, uint64_t now);

/* A whole RTCM frame came out of the body. */
void ntrip_note_frame(ntrip_t *s);

const ntrip_status_t *ntrip_status(const ntrip_t *s);
const char *ntrip_state_name(ntrip_state_t st);
const char *ntrip_cat_name(ntrip_cat_t c);

/* ---- pieces, exposed for the host test -------------------------------------- */

/* Base64 of in[0..n) into out (NUL-terminated). Returns the length, or 0 if
 * cap is too small. */
size_t ntrip_base64(const uint8_t *in, size_t n, char *out, size_t cap);

/* The request for cfg at version 2 or 1, with the Ntrip-GGA header when gga
 * is not NULL (version 2 only). Returns its length, 0 if it does not fit. */
size_t ntrip_build_request(const ntrip_cfg_t *cfg, int version, const char *gga, char *out, size_t cap);

/* End of the reply header in data[0..n): true with hdr_len (the header text
 * without its closing line breaks) and body_off (where the body starts). */
bool ntrip_header_end(const uint8_t *data, size_t n, size_t *hdr_len, size_t *body_off);
/* data[0..n) is exactly an "ICY ..." status line and its line break. */
bool ntrip_icy_line_only(const uint8_t *data, size_t n);

typedef struct {
    ntrip_cat_t cat;
    bool chunked;
    bool v2_not_understood;      /* a 1.0 request is worth one try              */
    const char *message;         /* static text                                 */
} ntrip_reply_t;

/* The caster's reply: hdr[0..hdr_len) the header, body[0..body_n) the first
 * body bytes (may be 0). */
ntrip_reply_t ntrip_classify(const char *hdr, size_t hdr_len, const uint8_t *body, size_t body_n);

/* Chunked decoding: feeds data, hands the payload to out (which may take
 * less, then decoding stops there). Returns the input bytes used. */
typedef size_t (*ntrip_chunk_out_t)(void *ctx, const uint8_t *data, size_t len);
void ntrip_chunk_init(ntrip_chunk_t *c);
size_t ntrip_chunk_feed(ntrip_chunk_t *c, const uint8_t *data, size_t len, ntrip_chunk_out_t out, void *ctx);

/* A $GPGGA sentence with its checksum, without CR LF: UTC time of day
 * [s, 0 .. 86400), position, GGA quality, satellites used, HDOP, height
 * above mean sea level and the geoid separation [m]. Returns its length, 0
 * if it does not fit. */
size_t ntrip_gga_format(char *out, size_t cap, double utc_s, double lat_deg, double lon_deg, int quality,
                        int n_sv, float hdop, double hgt_msl_m, float undulation_m);

#endif /* NTRIP_PROTO_H */
