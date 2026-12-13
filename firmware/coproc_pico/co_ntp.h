/*
 * The NTP server on the coprocessor (plans/ntp-server.md, "Coprocessor";
 * plans/coprocessor-split.md, "Time across the link").
 *
 * The receiver's PPS is wired to both boards. This board times the edges
 * itself (link_co.c's edge interrupt) and runs its own time model
 * (core/gnss_time.c) on its own clock; the main unit only names the second
 * of each edge: every nav epoch comes over as LINK_MSG_GNSS_EPOCH with its
 * time of validity in main-unit time. The edge it names is paired with
 * this board's last edge through the sync line's fit (within
 * CO_NTP_MATCH_US), or, with no fit yet, by the epoch's arrival (it must
 * come within CO_NTP_ARRIVE_MAX_US of its time of validity). The paired
 * epoch goes into gnss_time_epoch() with the local edge, so the time
 * served has no link time fit in it, only the PPS.
 *
 * Requests on UDP 123 (station and AP) through app/web/ntp_wifi.c; the
 * AP's DHCP offers the address as option 42. The web setting ntp_server
 * switches it, as on a one-board unit. Status to the main unit at 1 Hz
 * (LINK_MSG_NTP_STATUS).
 */
#ifndef CO_NTP_H
#define CO_NTP_H

#include <stdbool.h>
#include <stdint.h>

#include "link.h"

#define CO_NTP_MATCH_US      2000u   /* fitted edge to named edge           */
#define CO_NTP_ARRIVE_MAX_US 400000u /* epoch arrival after its validity    */

/* After the web server (Wi-Fi) started. */
void co_ntp_init(void);
void co_ntp_enable(bool on);
void co_ntp_on_msg(const link_msg_t *m);
bool co_ntp_poll(link_t *l, uint64_t now_us);
void co_ntp_print(uint64_t now_us);

#endif
