/*
 * Firmware updates on the coprocessor (plans/coprocessor-split.md, Phase 4).
 *
 * - POST /update: the main unit's UF2, passed on over the link
 *   (LINK_MSG_OTA_BEGIN, the bytes on the OTA stream as the main unit's
 *   credit allows, the TCP window opened only as they leave) and answered
 *   with the main unit's result (LINK_MSG_OTA_END). The main unit writes and
 *   reboots into it (app/ota_link.c).
 * - POST /update_co: this board's own UF2, written by app/ota.c here (A/B
 *   partitions, try before you buy), with the buy held until the main unit
 *   has answered on the link, so an image that can't reach it falls back.
 *
 * The update messages are frozen (link_msg.h): both work whatever the main
 * unit's message set. For a pair update that changes the message set,
 * update either board first; the link then reports a protocol mismatch and
 * carries only the update until the other one follows.
 */
#ifndef CO_OTA_H
#define CO_OTA_H

#include <stdbool.h>
#include <stdint.h>

#include "link.h"

typedef struct {
    bool     busy;           /* a main-unit upload is being passed on */
    uint32_t forwarded;      /* bytes of it sent to the main unit       */
    uint32_t length;
    uint32_t uploads, failures;
} co_ota_status_t;

void co_ota_init(void);
void co_ota_on_msg(const link_msg_t *m);
void co_ota_on_peer_new(void);
bool co_ota_poll(link_t *l, uint64_t now_us);
void co_ota_get_status(co_ota_status_t *s);

#endif
