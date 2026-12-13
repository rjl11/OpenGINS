#ifndef OTA_H
#define OTA_H

/* Firmware update over the network (plans/ota-update.md). The flash holds a
 * partition table with two application partitions, A and B; the image runs
 * from one of them and a new UF2, sent as the body of POST /update, is
 * written into the other. The unit then reboots into it with a FLASH_UPDATE
 * boot. The image is built "try before you buy" (TBYB): the bootrom runs it
 * once under a 16.7 s watchdog, and only once it calls ota_poll()'s buy (a few
 * seconds into the main loop) does it become the image that boots; a new
 * image that hangs or faults before that falls back to the previous one.
 *
 * Pico-only (app/): bootrom, flash and lwIP's httpd. Core 0 only. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "web/jsonw.h"

#ifndef OTA_URI /* the network coprocessor's own update is /update_co */
#define OTA_URI "/update"
#endif

/* At boot, before the main loop: which partition runs, whether this boot
 * still has to be bought, and how the last update went. */
void ota_init(void);

/* Main loop: the buy, the flash writes of a transfer in progress (one 4 KB
 * sector per call) and the reboot after a complete one. Returns true when it
 * did work. */
bool ota_poll(uint64_t now);

/* True while an update is received or written (the status text says so). */
bool ota_busy(void);

/* "ota" in /status.json: partition, state, progress, why an update is refused. */
void ota_json(jw_t *w);

/* ---- lwIP context (app/web/web.c's httpd POST hooks) ------------------- */

/* POST /update starts. False refuses it (httpd answers 400); the reason is in
 * /status.json ("ota.why"). On true the window is manual: httpd_post_data_
 * recved() is called by ota_poll() as the data is written. */
bool ota_post_begin(void *connection, int content_len);

/* Body bytes of that connection (one pbuf segment at a time). */
void ota_post_data(void *connection, const void *data, size_t len);

/* The POST ended (complete, or the connection closed). True if it was the
 * update's connection; then the reply JSON is in out. */
bool ota_post_finished(void *connection, char *out, size_t cap, size_t *out_len);

/* ---- another transport (plans/coprocessor-split.md, Phase 4) ------------
 * On the main unit of the split the body comes over the link
 * (app/ota_link.c) rather than from httpd: the same begin / data / finished
 * calls (main loop, connection a token), with these in place of httpd's
 * window. */

/* Called as body bytes are written (or dropped after a failure); final on
 * the last of them, after which ota_post_finished() gives the result. */
typedef void (*ota_ack_fn)(void *connection, uint32_t n, bool final);
void ota_set_ack(ota_ack_fn fn);

/* Body bytes ota_post_data() takes now (0 when no update is open). */
uint32_t ota_rx_room(void);

/* Why the last update was refused or failed ("" if none). */
const char *ota_error(void);

/* The buy also waits for ok() (the peer board answered on the link, so an
 * image that can't reach it falls back); NULL: no condition. */
void ota_set_buy_gate(bool (*ok)(void));

#endif
