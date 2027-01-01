/*
 * Host test of the um980 driver's boot state machine (um980_cfg.c) against a
 * simulated receiver whose COM1, COM2 or COM3 is wired to our UART: the port
 * is found, everything is provisioned on it, and a saved receiver is left
 * alone. The replies follow the bench results in plans/gnss-um98x-config.md;
 * the simulator is no proof of what a real receiver does.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "port.h"
#include "um980.h"

uint64_t host_time_us;

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); s_fail++; } } while (0)

/* ---- The receiver ------------------------------------------------------ */

#define MAX_ITEMS 40
typedef struct {
    unsigned baud[4];              /* by port, 1-3 */
    char cfg[MAX_ITEMS][64];
    int  n_cfg;
    char logs[MAX_ITEMS][40];      /* "BESTNAVB COM1 0.05" */
    int  n_logs;
    char mode[40];
} rx_cfg_t;

typedef struct { uint64_t t; unsigned baud; size_t len; uint8_t d[600]; } event_t;

static struct {
    int      wired;                /* the port our UART is on */
    rx_cfg_t now, saved;
    uint64_t ready_us;             /* booting until then */
    uint64_t next_nav_us;
    unsigned host_baud;
    bool     mute_versiona;        /* never answers VERSIONA */
    uint64_t late_us;              /* extra delay of the first VERSIONA log */
    int      writes;               /* commands that change something */
    int      rxtype;
    int      foreign_logs;         /* logs asked for on a port that isn't ours */
    event_t  ev[256];
    int      n_ev;
} sim;

static uint8_t s_ring[1u << 16];
static uart_dma_t s_uart;

static void factory(rx_cfg_t *c)
{
    memset(c, 0, sizeof *c);
    for (int i = 1; i <= 3; i++) c->baud[i] = 115200;
    strcpy(c->mode, "MODE ROVER UAV");
    strcpy(c->cfg[c->n_cfg++], "SIGNALGROUP 4 5");
    strcpy(c->cfg[c->n_cfg++], "RTK TIMEOUT 600");
}

static void put(const void *d, size_t len, uint64_t delay)
{
    if (sim.n_ev >= 256 || len > sizeof sim.ev[0].d) { printf("simulator queue full\n"); exit(1); }
    event_t *e = &sim.ev[sim.n_ev++];
    e->t = host_time_us + delay;
    e->baud = sim.now.baud[sim.wired];
    e->len = len;
    memcpy(e->d, d, len);
}

static void line(const char *s, uint64_t delay)
{
    char b[300];
    int n = snprintf(b, sizeof b, "%s\r\n", s);
    put(b, (size_t)n, delay);
}

static void frame(uint16_t id, const uint8_t *body, uint16_t len, uint64_t delay)
{
    uint8_t f[600] = { 0xAA, 0x44, 0xB5 };
    f[4] = (uint8_t)id; f[5] = (uint8_t)(id >> 8);
    f[6] = (uint8_t)len; f[7] = (uint8_t)(len >> 8);
    memcpy(f + UM980_BIN_HEADER_LEN, body, len);
    size_t n = UM980_BIN_HEADER_LEN + len;
    uint32_t c = um980_bin_crc32(f, n);
    for (int i = 0; i < 4; i++) f[n + (size_t)i] = (uint8_t)(c >> (8 * i));
    put(f, n + 4u, delay);
}

/* CONFIG lines with the same key replace each other. */
static size_t key_len(const char *s)
{
    const char *p = strchr(s, ' ');
    if (p == NULL) return strlen(s);
    if (strncmp(s, "RTK ", 4) == 0 || strncmp(s, "SMOOTH ", 7) == 0 || strncmp(s, "PPP ", 4) == 0) {
        const char *q = strchr(p + 1, ' ');
        if (q != NULL) p = q;
    }
    return (size_t)(p - s);
}

static void set_cfg(const char *item)
{
    size_t k = key_len(item);
    int i;
    for (i = 0; i < sim.now.n_cfg; i++) {
        if (key_len(sim.now.cfg[i]) == k && strncmp(sim.now.cfg[i], item, k) == 0) break;
    }
    if (i == sim.now.n_cfg) sim.now.n_cfg++;
    snprintf(sim.now.cfg[i], sizeof sim.now.cfg[i], "%.63s", item);
}

static void reboot(void) { sim.ready_us = host_time_us + 5000000u; sim.n_ev = 0; }

static void command(const char *c)
{
    char b[200];
    int port;

    if (strstr(c, "RXTYPE") != NULL) sim.rxtype++;
    if (host_time_us < sim.ready_us || sim.host_baud != sim.now.baud[sim.wired]) return;
    snprintf(b, sizeof b, "$command,%s,response: OK*00", c);

    if (strcmp(c, "VERSIONB") == 0) {
        uint8_t v[308] = { UM980_PRODUCT_UM982 };
        strcpy((char *)v + 4, "R4.10Build25623");
        line(b, 100000);
        frame(UM980_MSG_VERSION, v, sizeof v, 150000);
        return;
    }
    if (sscanf(c, "VERSIONA COM%d", &port) == 1) {
        line(b, 100000);
        if (port == sim.wired && !sim.mute_versiona) {
            line("#VERSIONA,97,GPS,FINE,2444,241114900,0,0,18,13;\"UM982\",\"R4.10Build25623\"*00", 150000 + sim.late_us);
            sim.late_us = 0;
        }
        return;
    }
    if (strcmp(c, "CONFIG") == 0) {
        line(b, 100000);
        for (int i = 0; i < sim.now.n_cfg; i++) {
            snprintf(b, sizeof b, "$CONFIG,X,CONFIG %s*00", sim.now.cfg[i]);
            line(b, 110000);
        }
        for (int i = 1; i <= 3; i++) {
            snprintf(b, sizeof b, "$CONFIG,COM%d,CONFIG COM%d %u*00", i, i, sim.now.baud[i]);
            line(b, 110000);
        }
        return;
    }
    if (strcmp(c, "MODE") == 0) {
        line(b, 100000);
        snprintf(b, sizeof b, "#MODE,97,GPS,FINE,0,0,0,0,18,1;%s*00", sim.now.mode);
        line(b, 110000);
        return;
    }
    if (strcmp(c, "UNILOGLIST") == 0) {
        line(b, 100000);
        snprintf(b, sizeof b, "<%d", sim.now.n_logs);
        line(b, 110000);
        for (int i = 0; i < sim.now.n_logs; i++) {
            snprintf(b, sizeof b, "<\t%s ", sim.now.logs[i]);
            line(b, 110000);
        }
        return;
    }

    sim.writes++;
    if (strcmp(c, "FRESET") == 0) {
        factory(&sim.now);
        sim.saved = sim.now;
        reboot();
        return;
    }
    if (strcmp(c, "RESET") == 0) {
        sim.now = sim.saved;
        reboot();
        return;
    }
    line(b, 100000); /* at the old baud */
    unsigned baud;
    if (strcmp(c, "SAVECONFIG") == 0) {
        sim.saved = sim.now;
    } else if (sscanf(c, "CONFIG COM%d %u", &port, &baud) == 2) {
        sim.now.baud[port] = baud;
    } else if (strncmp(c, "CONFIG ", 7) == 0) {
        set_cfg(c + 7);
        if (strstr(c, "SIGNALGROUP") != NULL) { sim.saved = sim.now; reboot(); }
    } else if (strncmp(c, "MODE ", 5) == 0) {
        snprintf(sim.now.mode, sizeof sim.now.mode, "%.39s", c);
    } else if (strncmp(c, "UNLOG", 5) == 0) {
        char want[8] = "", log[24] = "";
        sscanf(c, "UNLOG %7s %23s", want, log);
        if (want[0] == '\0') snprintf(want, sizeof want, "COM%d", sim.wired);
        int n = 0;
        for (int i = 0; i < sim.now.n_logs; i++) {
            bool hit = strstr(sim.now.logs[i], want) != NULL && strncmp(sim.now.logs[i], log, strlen(log)) == 0;
            if (!hit) memmove(sim.now.logs[n++], sim.now.logs[i], sizeof sim.now.logs[0]);
        }
        sim.now.n_logs = n;
    } else if (sscanf(c, "%*s COM%d", &port) == 1) {
        if (port != sim.wired) sim.foreign_logs++;
        if (sim.now.n_logs < MAX_ITEMS) {
            snprintf(sim.now.logs[sim.now.n_logs++], sizeof sim.now.logs[0], "%.39s", c);
        }
    } else {
        printf("unknown command \"%s\"\n", c);
        s_fail++;
    }
}

static bool has_log(const char *l)
{
    for (int i = 0; i < sim.now.n_logs; i++) if (strcmp(sim.now.logs[i], l) == 0) return true;
    return false;
}

static void sim_step(void)
{
    char nav[40];
    snprintf(nav, sizeof nav, "BESTNAVB COM%d 0.05", sim.wired);
    if (host_time_us >= sim.ready_us && has_log(nav) && host_time_us >= sim.next_nav_us) {
        static const uint8_t body[UM980_BESTNAV_MIN_LEN];
        frame(UM980_MSG_BESTNAV, body, sizeof body, 0);
        sim.next_nav_us = host_time_us + 50000u;
    }
    int n = 0;
    for (int i = 0; i < sim.n_ev; i++) {
        event_t *e = &sim.ev[i];
        if (e->t > host_time_us) {
            if (n != i) sim.ev[n] = *e;
            n++;
        } else if (e->baud == sim.host_baud) {
            for (size_t k = 0; k < e->len; k++) {
                s_ring[s_uart.rx_wr] = e->d[k];
                s_uart.rx_wr = (s_uart.rx_wr + 1u) & s_uart.rx_mask;
            }
        }
    }
    sim.n_ev = n;
}

/* ---- The UART ---------------------------------------------------------- */

void uart_dma_set_baud(uart_dma_t *u, unsigned baud) { (void)u; sim.host_baud = baud; }
void uart_dma_poll(uart_dma_t *u) { (void)u; }
uint64_t uart_dma_rx_snapshot(uart_dma_t *u) { return u->rx_snap_us = host_time_us; }
void uart_dma_rx_flush(uart_dma_t *u) { u->rx_rd = u->rx_wr; }
bool uart_dma_tx_idle(const uart_dma_t *u) { (void)u; return true; }
bool uart_dma_write(uart_dma_t *u, const void *data, size_t len)
{
    char b[160];
    (void)u;
    if (len < 2 || len >= sizeof b) return false;
    memcpy(b, data, len - 2); /* without CR LF */
    b[len - 2] = '\0';
    command(b);
    return true;
}

/* ---- Tests ------------------------------------------------------------- */

static um980_t g;

/* A Pico boot, run until RUN, an error, or limit_s. */
static void boot(unsigned limit_s)
{
    const um980_config_t cfg = { .dual_antenna = true, .verbose = getenv("VERBOSE") != NULL };
    um980_nav_t nav;
    memset(&s_uart, 0, sizeof s_uart);
    s_uart.rx_buf = s_ring;
    s_uart.rx_mask = sizeof s_ring - 1u;
    sim.writes = sim.foreign_logs = 0;
    um980_init(&g, &s_uart, &cfg);
    uint64_t end = host_time_us + limit_s * 1000000ull;
    while (host_time_us < end && um980_state(&g) != UM980_ST_RUN && um980_last_error(&g) == UM980_OK) {
        host_time_us += 5000;
        sim_step();
        while (um980_poll(&g, &nav)) { }
    }
}

static void run_for(unsigned ms)
{
    um980_nav_t nav;
    for (unsigned i = 0; i < ms; i += 5) {
        host_time_us += 5000;
        sim_step();
        while (um980_poll(&g, &nav)) { }
    }
}

static void new_receiver(int wired)
{
    memset(&sim, 0, sizeof sim);
    sim.wired = wired;
    factory(&sim.now);
    sim.saved = sim.now;
}

static void check_provisioned(int p)
{
    static const char *const k_logs[] = { "BESTNAVB COM%d 0.05", "STADOPB COM%d 1", "UNIHEADINGB COM%d 0.05",
                                          "GPGSA COM%d 1", "GPGSV COM%d 1", "HWSTATUSB COM%d 1" };
    CHECK(um980_state(&g) == UM980_ST_RUN);
    CHECK(um980_last_error(&g) == UM980_OK);
    CHECK(um980_port(&g) == (unsigned)p);
    CHECK(!g.degraded);
    CHECK(sim.now.n_logs == 6);
    for (int i = 0; i < 6; i++) {
        char l[40];
        snprintf(l, sizeof l, k_logs[i], p);
        CHECK(has_log(l));
    }
    for (int i = 1; i <= 3; i++) CHECK(sim.now.baud[i] == 460800);
    CHECK(sim.foreign_logs == 0);
}

int main(void)
{
    for (int p = 1; p <= 3; p++) {
        /* A factory-new receiver on this port. */
        new_receiver(p);
        boot(300);
        check_provisioned(p);
        CHECK(um980_stats(&g)->provisions == 1);

        /* The next boot finds it saved and writes nothing. */
        boot(30);
        check_provisioned(p);
        CHECK(sim.writes == 0);
        CHECK(um980_stats(&g)->provisions == 0);

        /* The raw observations go to the same port, and stop there. */
        char l[40];
        um980_set_obs(&g, 10);
        run_for(500);
        snprintf(l, sizeof l, "OBSVMCMPB COM%d 0.1", p);
        CHECK(has_log(l));
        CHECK(sim.now.n_logs == 13);
        CHECK(sim.foreign_logs == 0);
        um980_set_obs(&g, 0);
        run_for(500);
        check_provisioned(p);

        /* The plug moved to another port while running: found again there,
         * and the logs move with it. */
        int q = p % 3 + 1;
        sim.wired = q;
        run_for(200000);
        check_provisioned(q);
        CHECK(um980_stats(&g)->provisions == 1);
    }

    /* A reply to "VERSIONA COM1" that arrives while COM2 is being asked
     * must not make it COM2. */
    new_receiver(1);
    sim.late_us = 1000000;
    boot(300);
    check_provisioned(1);

    /* No port answers: an error, and nothing written. */
    new_receiver(3);
    sim.mute_versiona = true;
    boot(60);
    CHECK(um980_last_error(&g) == UM980_E_PORT);
    CHECK(um980_port(&g) == 0);
    CHECK(sim.writes == 0);
    um980_reconfigure(&g); /* the web page's button: detect, don't write */
    run_for(5000);
    CHECK(sim.writes == 0);
    sim.mute_versiona = false; /* it recovers by itself */
    run_for(200000);
    check_provisioned(3);

    CHECK(sim.rxtype == 0);
    printf(s_fail ? "%d checks FAILED\n" : "all passed\n", s_fail);
    return s_fail != 0;
}
