/*
 * A unit on Linux for the real log server: core/upl/ over a socket, the
 * files of a folder as its card. For tests of the client against
 * OpenGINS-server; --faults spoils that share of the requests.
 *
 *   gcc -O2 -Wall -Wextra -I firmware/core/upl -I firmware/core -I firmware/core/port -I firmware/tools/host \
 *       -I common -I firmware/core/drivers/um980 firmware/tools/upl_unit/upl_unit.c firmware/core/upl/upl_*.c \
 *       firmware/core/log_end.c -o temp/upl_unit
 *   temp/upl_unit HOST PORT UNIT KEY FOLDER VOLUME [--all] [--faults SHARE] [--seed N] [--speed N] [--rate KBS] [--for S]
 *
 * --speed: the client's clock runs N times faster (its waiting times are
 * seconds; --rate after it). Ends 0 when everything is up to date, 1 after --for S seconds.
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "log_end.h"
#include "log_rec.h"
#include "upl_client.h"

#define MAX_FILES 600
static upl_t s_u;
static upl_file_t s_table[MAX_FILES], s_have[MAX_FILES];
static uint32_t s_n;
static uint8_t s_buf[UPL_CHUNK_MAX];
static const char *s_folder;
static int s_fd = -1;
static bool s_connecting;

/* faults */
enum { F_NONE, F_CUT, F_SPOIL, F_LOSE, F_FORGE, F_SPOIL_REPLY, F_KINDS };
static double s_share;
static unsigned s_faults[F_KINDS];
static int s_fault;
static uint32_t s_req; /* the request s_fault belongs to */

static double s_speed = 1;
static uint64_t now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)(((double)t.tv_sec + (double)t.tv_nsec * 1e-9) * 1e6 * s_speed);
}

static bool io_connect(void *c, const char *host, uint16_t port)
{
    (void)c;
    char p[8];
    struct addrinfo hint = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM }, *a;
    snprintf(p, sizeof p, "%u", port);
    if (getaddrinfo(host, p, &hint, &a) != 0) return false;
    s_fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
    const int r = connect(s_fd, a->ai_addr, a->ai_addrlen);
    freeaddrinfo(a);
    s_connecting = true;
    return r == 0 || errno == EINPROGRESS;
}
static void io_close(void *c)
{
    (void)c;
    if (s_fd >= 0) close(s_fd);
    s_fd = -1;
}
static size_t io_send(void *c, const void *p, size_t n)
{
    (void)c;
    static uint8_t copy[UPL_CHUNK_MAX];
    if (s_req != s_u.requests) {
        s_req = s_u.requests;
        s_fault = drand48() < s_share ? 1 + (int)(drand48() * (F_KINDS - 1)) : F_NONE;
        s_faults[s_fault]++;
    }
    const bool body = s_u.sent >= s_u.hdr_n;
    if (body && s_fault == F_CUT) {
        n = n > 1 ? n / 2 : 1;
        if (send(s_fd, p, n, MSG_NOSIGNAL) >= 0) shutdown(s_fd, SHUT_RDWR);
        s_fault = F_NONE;
        return 0;
    }
    if (body && s_fault == F_SPOIL) {
        memcpy(copy, p, n);
        copy[n / 2] ^= 0x10;
        p = copy;
    }
    const ssize_t k = send(s_fd, p, n, MSG_NOSIGNAL);
    return k > 0 ? (size_t)k : 0;
}
static void path_of(const upl_file_t *f, char *out, size_t cap)
{
    snprintf(out, cap, "%s/%s%05u.BIN", s_folder, f->sum ? "SUM" : "LOG", f->num);
}
static int io_read(void *c, uint32_t vol, const upl_file_t *f, uint64_t off, uint8_t *buf, uint32_t n)
{
    (void)c; (void)vol;
    static int later;
    if (++later % 7 == 0) return 0; /* a slow card */
    char p[512];
    path_of(f, p, sizeof p);
    const int fd = open(p, O_RDONLY);
    const bool ok = fd >= 0 && pread(fd, buf, n, (off_t)off) == (ssize_t)n;
    if (fd >= 0) close(fd);
    return ok ? 1 : -1;
}
static size_t io_status(void *c, char *out, size_t cap)
{
    (void)c;
    return (size_t)snprintf(out, cap, "{\"fw\":\"upl_unit\",\"uptime_s\":1,\"position\":{\"lat_deg\":58.0,\"lon_deg\":20.0,\"fix\":\"single\"}}");
}
static void io_random(void *c, uint8_t *out, size_t n)
{
    (void)c;
    if (getentropy(out, n) != 0) abort();
}

static bool read_blocks(void *ctx, uint32_t first, uint8_t *buf, uint32_t n)
{
    return pread(*(int *)ctx, buf, n * 512u, (off_t)first * 512) == (ssize_t)(n * 512u);
}
static int newest(const void *a, const void *b)
{
    const upl_file_t *x = a, *y = b;
    return x->num != y->num ? (x->num < y->num ? 1 : -1) : (int)y->sum - (int)x->sum;
}
static void scan(void)
{
    static uint8_t b[64 * 512];
    DIR *d = opendir(s_folder);
    struct dirent *e;
    while (d && (e = readdir(d)) != NULL && s_n < MAX_FILES) {
        upl_file_t f = { .closed = true, .sum = e->d_name[0] == 'S' };
        char p[512];
        struct stat st;
        uint32_t used;
        if (sscanf(e->d_name + 3, "%5u.BIN", &f.num) != 1) continue;
        path_of(&f, p, sizeof p);
        int fd = open(p, O_RDONLY);
        if (fd < 0 || fstat(fd, &st) != 0) continue;
        if (log_end_find(read_blocks, &fd, f.num, (uint32_t)(st.st_size / 512), b, 64, &used, &f.nonce) == LOG_END_OK) {
            f.length = (uint64_t)used * 512u;
            s_have[s_n++] = f;
        }
        close(fd);
    }
    if (d) closedir(d);
    qsort(s_have, s_n, sizeof s_have[0], newest);
}

static void poll_net(void)
{
    static uint8_t b[16384];
    if (s_fd < 0) {
        usleep(200);
        return;
    }
    const bool out = s_connecting || s_u.st == UPL_SENDING;
    struct pollfd p = { .fd = s_fd, .events = (short)(POLLIN | (out ? POLLOUT : 0)) };
    if (poll(&p, 1, 1) <= 0) return;
    if (s_connecting && (p.revents & (POLLOUT | POLLERR | POLLHUP))) {
        int err = 0;
        socklen_t l = sizeof err;
        getsockopt(s_fd, SOL_SOCKET, SO_ERROR, &err, &l);
        s_connecting = false;
        if (err) {
            io_close(NULL);
            upl_on_closed(&s_u, "refused", now());
        } else {
            upl_on_connected(&s_u, now());
        }
        return;
    }
    if (!(p.revents & (POLLIN | POLLHUP | POLLERR))) return;
    const ssize_t n = recv(s_fd, b, sizeof b, 0);
    if (n < 0 && errno == EAGAIN) return;
    if (n <= 0 || s_fault == F_LOSE) {
        io_close(NULL);
        upl_on_closed(&s_u, "closed", now());
        return;
    }
    if (s_fault == F_FORGE) {
        static const char k[] = "HTTP/1.1 200 OK\r\nContent-Length: 36\r\n"
            "X-Body-SHA256: 0000000000000000000000000000000000000000000000000000000000000000\r\n"
            "X-Auth: 0000000000000000000000000000000000000000000000000000000000000000\r\n\r\n"
            "{\"length\":9999999999,\"complete\":true}";
        s_fault = F_NONE;
        upl_rx(&s_u, (const uint8_t *)k, sizeof k - 1, now());
        return;
    }
    if (s_fault == F_SPOIL_REPLY) b[n - 2] ^= 1;
    upl_rx(&s_u, b, (size_t)n, now());
}

int main(int argc, char **argv)
{
    static const upl_io_t io = { NULL, io_connect, io_send, io_close, io_read, io_status, io_random, NULL };
    upl_cfg_t c = { .on = true, .status_s = 10 };
    double secs = 60;
    if (argc < 7) {
        fprintf(stderr, "upl_unit HOST PORT UNIT KEY FOLDER VOLUME [options]\n");
        return 2;
    }
    srand48(1);
    for (int i = 7; i < argc; i++) {
        if (!strcmp(argv[i], "--all")) c.all = true;
        else if (!strcmp(argv[i], "--faults")) s_share = atof(argv[++i]);
        else if (!strcmp(argv[i], "--seed")) srand48(atol(argv[++i]));
        else if (!strcmp(argv[i], "--speed")) s_speed = atof(argv[++i]);
        else if (!strcmp(argv[i], "--rate")) c.rate = (uint32_t)(atof(argv[++i]) * 1000 / s_speed);
        else if (!strcmp(argv[i], "--for")) secs = atof(argv[++i]);
    }
    snprintf(c.host, sizeof c.host, "%s", argv[1]);
    c.port = (uint16_t)atoi(argv[2]);
    for (int i = 0; i < 32; i++) {
        unsigned v = 0;
        sscanf(argv[4] + 2 * i, "%2x", &v);
        c.key[i] = (uint8_t)v;
    }
    s_folder = argv[5];
    log_rec_init();
    scan();
    upl_init(&s_u, &io, argv[3], "upl_unit", s_buf, sizeof s_buf, s_table, MAX_FILES);
    upl_set_files(&s_u, (uint32_t)strtoul(argv[6], NULL, 16), s_have, s_n);
    upl_configure(&s_u, &c, "00", now());
    upl_set_net(&s_u, true, now());
    printf("files %u\n", s_n);
    fflush(stdout);
    if (s_n == 0) return 2;
    const uint64_t end = now() + (uint64_t)(secs * 1e6 * s_speed);
    upl_status_t st;
    bool all_known = false;
    do {
        while (upl_tick(&s_u, now())) {}
        poll_net();
        upl_status(&s_u, &st);
        all_known = s_u.n_files > 0;
        for (uint32_t i = 0; i < s_u.n_files; i++) all_known &= s_u.files[i].known;
    } while (now() < end && !(all_known && st.files_left == 0 && s_u.st == UPL_READY));
    const bool ok = all_known && st.files_left == 0;
    printf("%s: %llu bytes, %u files, %u requests, %u losses, faults cut %u spoiled %u lost %u forged %u reply %u, last error '%s', state %s\n",
           ok ? "up to date" : "NOT DONE", (unsigned long long)st.bytes_sent, st.files_done, s_u.requests, st.losses,
           s_faults[F_CUT], s_faults[F_SPOIL], s_faults[F_LOSE], s_faults[F_FORGE], s_faults[F_SPOIL_REPLY], st.error, st.state);
    return ok ? 0 : 1;
}
