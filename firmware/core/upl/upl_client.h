/*
 * The unit's side of the log upload (OpenGINS-server, docs/protocol.md;
 * plans/remote-log-upload.md): opens a session, says hello with the card's
 * files, sends the status and the files, and goes on where the server is
 * after any interruption. Platform-free, no heap; never waits.
 *
 * The platform owns the connection and the card (upl_io_t) and calls
 * upl_tick() often, upl_on_connected() / upl_on_closed() / upl_rx() as the
 * connection reports. One request at a time: the chunk, the hello list and
 * the replies share one buffer.
 *
 * Nothing the server says counts before its signature is checked; a reply
 * without a valid one is a lost connection.
 *
 * Host tests: tools/test_upl.c (a server in the test), tools/upl_unit/ (a
 * unit on Linux against the real server).
 */
#ifndef UPL_CLIENT_H
#define UPL_CLIENT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "upl_auth.h"
#include "upl_http.h"

#define UPL_CHUNK_MAX   65536u /* the server's limit for a body              */
#define UPL_HOST_MAX    63u
#define UPL_UNIT_MAX    32u
#define UPL_BAD_MAX     21u    /* a file with this many points is left alone */
#define UPL_BAD_REFUSED 7u     /* refused, or not readable                   */
#define UPL_BAD_SPOILED 1u     /* a chunk that arrived spoiled               */

/* Seconds. */
#define UPL_CONNECT_S   10u    /* resolve and connect                        */
#define UPL_REPLY_S     30u    /* no progress of a request for this long     */
#define UPL_HELLO_S     60u    /* a new hello, for what the server wants     */
#define UPL_TAIL_S      60u    /* the growing summary, when it has new bytes */
#define UPL_FULL_S      600u   /* the server's disk is full                  */

/* One file of the card. The caller fills in the first part. */
typedef struct {
    uint32_t num, nonce;
    uint64_t length;    /* bytes that can be sent now                         */
    bool     sum;       /* SUMnnnnn.BIN, else LOGnnnnn.BIN                    */
    bool     closed;    /* nothing will be added                              */
    /* the client's */
    bool     known;     /* have and complete are the server's                 */
    bool     complete, want;
    uint8_t  bad;       /* points since the last chunk that was taken         */
    uint64_t have;
} upl_file_t;

typedef struct {
    void *ctx;
    /* Resolve and connect; upl_on_connected() or upl_on_closed() follows.
     * False: could not start. */
    bool (*connect)(void *ctx, const char *host, uint16_t port);
    /* As many bytes as fit now; how many (0: later). */
    size_t (*send)(void *ctx, const void *p, size_t n);
    /* No upl_on_closed() follows. */
    void (*close)(void *ctx);
    /* n bytes of file f from off into buf: 1 done, 0 not yet (asked again
     * with the same values), -1 cannot be read. */
    int (*read)(void *ctx, uint32_t vol, const upl_file_t *f, uint64_t off, uint8_t *buf, uint32_t n);
    /* The status document into out; its length, 0 = none now. */
    size_t (*status)(void *ctx, char *out, size_t cap);
    void (*random)(void *ctx, uint8_t *out, size_t n);
    upl_sha256_fn sha256;
} upl_io_t;

typedef struct {
    bool     on;
    bool     all;                      /* every log, not only those asked for */
    char     host[UPL_HOST_MAX + 1u];
    uint16_t port;
    uint8_t  key[UPL_HASH];
    uint32_t rate;                     /* bytes/s at most, 0 = no limit       */
    uint32_t status_s;                 /* 0 = no status                       */
} upl_cfg_t;

typedef enum {
    UPL_OFF = 0,
    UPL_NO_NET,      /* waiting for a network                 */
    UPL_WAIT,        /* failed (error); again at retry_us     */
    UPL_CONNECTING,
    UPL_READY,       /* connected, between requests           */
    UPL_READING,     /* the card, for the next chunk          */
    UPL_SENDING,
    UPL_REPLY,       /* waiting for or reading the reply      */
} upl_state_t;

typedef enum { UPL_RQ_NONE, UPL_RQ_SESSION, UPL_RQ_HELLO, UPL_RQ_STATUS, UPL_RQ_PUT } upl_rq_t;

typedef struct {
    upl_cfg_t   cfg;
    upl_io_t    io;
    char        unit[UPL_UNIT_MAX + 1u], firmware[48], settings[17];
    uint8_t    *buf;                   /* a body, out or in                   */
    uint32_t    cap;
    upl_file_t *files;
    uint32_t    files_cap, n_files, vol;
    bool        have_files;            /* upl_set_files() was called          */

    upl_state_t st;
    bool        net_up;
    bool        hold;                  /* upl_pause()                         */
    uint64_t    t_state, t_progress, retry_us;
    uint32_t    fails;                 /* lost in a row                       */
    /* session */
    bool        session_open;
    char        session[33], nonce[33];
    uint8_t     skey[UPL_HASH];
    uint32_t    count;
    bool        greeted;               /* hello done with the present list    */
    uint64_t    t_hello, t_status, t_tail, t_files, t_next_chunk;
    /* the request in progress */
    upl_rq_t    rq;
    upl_file_t  cur;                   /* PUT: a copy, the list may change    */
    uint32_t    body_n;
    bool        final;
    char        auth[UPL_HEX + 1u];
    char        hdr[768];
    uint32_t    hdr_n, sent;
    upl_http_t  http;
    /* figures */
    const char *error;                 /* "" none                             */
    bool        refused;               /* the server does not take the key    */
    uint64_t    bytes_sent;            /* file bytes the server confirmed     */
    uint32_t    files_done, requests, losses;
    uint64_t    t_rate, rate_mark;
    uint32_t    rate_now;              /* bytes/s                             */
} upl_t;

/* buf: up to UPL_CHUNK_MAX, a whole number of 512-byte blocks, at least 4 KB.
 * files: room for the list. unit: 12 to 32 lower-case hex digits. */
void upl_init(upl_t *u, const upl_io_t *io, const char *unit, const char *firmware, uint8_t *buf, uint32_t cap,
              upl_file_t *files, uint32_t files_cap);
/* Takes effect at once; a change of server or key starts over. settings: a
 * hash of the unit's settings, at most 16 characters. */
void upl_configure(upl_t *u, const upl_cfg_t *c, const char *settings, uint64_t now);
void upl_set_net(upl_t *u, bool up, uint64_t now);
/* What is on the card, newest first. The whole list: what is missing is
 * taken for gone. What is known of files that stay is kept. */
void upl_set_files(upl_t *u, uint32_t vol, const upl_file_t *f, uint32_t n);
/* A listed file that is being written has grown, or is closed now. False: it
 * is not in the list. */
bool upl_grow(upl_t *u, uint32_t num, bool sum, uint32_t nonce, uint64_t length, bool closed);
/* Another limit [bytes/s, 0 = none] from the next chunk on. */
void upl_set_rate(upl_t *u, uint32_t rate);
/* No file chunks while on (the logger needs the card). */
void upl_pause(upl_t *u, bool on);

/* Returns true if it did something: call it again soon. */
bool upl_tick(upl_t *u, uint64_t now);
void upl_on_connected(upl_t *u, uint64_t now);
void upl_on_closed(upl_t *u, const char *why, uint64_t now);
void upl_rx(upl_t *u, const uint8_t *p, size_t n, uint64_t now);

typedef struct {
    const char *state;      /* for people                                    */
    const char *error;      /* the last one, "" = none                       */
    bool     connected;
    uint32_t files_left;    /* to be sent as things are, and their bytes     */
    uint64_t bytes_left;
    bool     sending;       /* a file: */
    bool     sum;
    uint32_t num;
    uint64_t at, length;
    uint32_t rate_now;
    uint64_t bytes_sent;
    uint32_t files_done, losses;
} upl_status_t;
void upl_status(const upl_t *u, upl_status_t *o);

/* "1234abcd/5eed0001/LOG00012.BIN" */
#define UPL_ID_MAX 48u
void upl_file_id(uint32_t vol, const upl_file_t *f, char out[UPL_ID_MAX]);

#endif /* UPL_CLIENT_H */
