/*
 * The upload of the SD logs to the log server (plans/remote-log-upload.md),
 * on units with APP_UPLOAD: core/upl/ on the platform's network and card.
 * The platform brings the module; the ESP32 port's is a task of its own
 * (firmware/ecu/main/upload.c there). The Picos have none yet.
 */
#ifndef UPLOAD_H
#define UPLOAD_H

#include <stdbool.h>
#include <stdint.h>

#include "settings.h"
#include "upl/upl_client.h"

typedef struct {
    upl_status_t s;
    char     unit[UPL_UNIT_MAX + 1u]; /* for admin unit-add on the server     */
    const char *net;                  /* "ethernet", "wifi", "" = none        */
    uint32_t files;                   /* on the card, as the server is told   */
} upload_view_t;

/* After web_init() and sd_log_init(). */
void upload_init(void);
/* The settings' upl_*; applied live. */
void upload_apply(const settings_t *s);
void upload_view(upload_view_t *out);

#endif /* UPLOAD_H */
