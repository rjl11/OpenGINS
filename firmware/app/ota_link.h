/*
 * The main unit's firmware update through the network coprocessor
 * (plans/coprocessor-split.md, Phase 4; APP_ROLE=main with OTA=on). The
 * browser's POST /update ends on the coprocessor, which sends the UF2 here:
 * LINK_MSG_OTA_BEGIN (its length), the bytes on the OTA stream, paced by
 * ota.c's receive FIFO (the stream's credit is ota_rx_room()), and gets the
 * result back as LINK_MSG_OTA_END. ota.c writes it as for an upload over
 * httpd and reboots into it; the new image is bought only once the
 * coprocessor has answered on the link (ota_set_buy_gate()), so an image
 * that can't reach it falls back to this one.
 *
 * The update messages are frozen (link_msg.h): this works whatever the
 * coprocessor's message set, so a pair on different versions can be
 * brought level.
 */
#ifndef OTA_LINK_H
#define OTA_LINK_H

#include "link.h"

void ota_link_init(void);
void ota_link_on_msg(const link_msg_t *m);
void ota_link_on_peer_new(void);
void ota_link_poll(link_t *l);

#endif
