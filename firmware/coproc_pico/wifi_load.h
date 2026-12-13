/*
 * Radio load for the link soak (plans/coprocessor-split.md, "Verification"
 * 1: the link with Wi-Fi busy): UDP broadcasts at a set rate on the network
 * web.c joined, so the CYW43's interrupts and lwIP run beside the link
 * harder than the pages alone. Off (rate 0) unless set on the console.
 */
#ifndef WIFI_LOAD_H
#define WIFI_LOAD_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t sent;
    uint32_t send_errors;
    uint32_t rate;          /* bytes/s asked */
} wifi_load_status_t;

void wifi_load_set_rate(uint32_t rate);

/* net_up: web.c has an address (station or AP). */
void wifi_load_poll(uint64_t now_us, bool net_up);

void wifi_load_get_status(wifi_load_status_t *s);

#endif
