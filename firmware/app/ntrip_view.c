/*
 * The NTRIP client's fix for the GGA and its status lines, from a snapshot
 * (ntrip.h), so they read the same whether the client runs on this board
 * (ntrip.c) or on the network coprocessor (svc_link.c). No lwIP here.
 */
#include <math.h>
#include <stdio.h>

#include "ntrip.h"
#include "ntrip_proto.h"

bool ntrip_fix_from_nav(const um980_nav_t *n, int quality, float hdop, ntrip_fix_t *f)
{
    if (!n->pos_usable || quality <= 0) return false;
    double tod = fmod((double)n->tow_ms / 1000.0 - (double)n->leap_s, 86400.0);
    if (tod < 0) tod += 86400.0;
    f->utc_s = tod;
    f->lat = n->lat_deg;
    f->lon = n->lon_deg;
    f->hgt = n->hgt_msl_m;
    f->und = n->undulation_m;
    f->n_sv = n->n_used;
    f->hdop = hdop > 0.0f ? hdop : 1.0f;
    f->quality = quality;
    return true;
}

void ntrip_snap_print(const ntrip_client_snap_t *s)
{
    if (!s->running || s->state == NTRIP_ST_OFF) return;
    printf("NTRIP %-11s %s:%u/%s on %s", ntrip_state_name((ntrip_state_t)s->state), s->host,
           (unsigned)s->port, s->raw_tcp ? "(raw tcp)" : s->mount, s->net);
    if (s->state == NTRIP_ST_STREAM) {
        printf("  v%u%s %lu frames %llu B, data %ld ms ago, GGA %lu", (unsigned)s->version,
               s->chunked ? " chunked" : "", (unsigned long)s->frames, (unsigned long long)s->bytes,
               (long)s->data_age_ms, (unsigned long)s->gga_sent);
    } else if (s->state == NTRIP_ST_WAIT) {
        printf("  retry in %ld s", (long)s->retry_in_s);
    }
    printf("  forwarded %lu, not selected %lu, refused %lu, crc %lu, skipped %lu, held max %lu, tx waits %lu, "
           "connects %lu\n",
           (unsigned long)s->forwarded, (unsigned long)s->not_selected, (unsigned long)s->refused,
           (unsigned long)s->crc_errors, (unsigned long)s->skipped, (unsigned long)s->held_max,
           (unsigned long)s->tx_waits, (unsigned long)s->connects);
    if (s->last_cat != NTRIP_CAT_NONE) {
        printf("      last: %s: %s%s%s\n", ntrip_cat_name((ntrip_cat_t)s->last_cat), s->message,
               s->first_line[0] ? " | " : "", s->first_line);
    }
}

void ntrip_snap_json(jw_t *w, const ntrip_client_snap_t *s)
{
    jw_obj(w, "ntrip");
    if (s == NULL || !s->running) {
        jw_str(w, "state", "not running");
        jw_end(w, '}');
        return;
    }
    jw_str(w, "state", ntrip_state_name((ntrip_state_t)s->state));
    jw_str(w, "net", s->net);
    jw_str(w, "caster", s->host);
    jw_int(w, "port", s->port);
    jw_str(w, "mount", s->raw_tcp ? "" : s->mount);
    jw_int(w, "version", s->version);
    jw_bool(w, "chunked", s->chunked);
    jw_str(w, "last_error", ntrip_cat_name((ntrip_cat_t)s->last_cat));
    jw_str(w, "message", s->message);
    jw_str(w, "first_line", s->first_line);
    jw_int(w, "frames", s->frames);
    jw_int(w, "bytes", (long long)s->bytes);
    if (s->state == NTRIP_ST_STREAM) jw_int(w, "data_age_ms", s->data_age_ms);
    else jw_null(w, "data_age_ms");
    if (s->state == NTRIP_ST_WAIT) jw_int(w, "retry_in_s", s->retry_in_s);
    jw_int(w, "gga_sent", s->gga_sent);
    jw_int(w, "connects", s->connects);
    jw_int(w, "streams", s->streams);
    jw_int(w, "forwarded", s->forwarded);
    jw_int(w, "not_selected", s->not_selected);
    jw_int(w, "refused", s->refused);
    jw_int(w, "crc_errors", s->crc_errors);
    jw_int(w, "skipped", s->skipped);
    jw_int(w, "held_max", s->held_max);
    jw_int(w, "tx_waits", s->tx_waits);
    jw_end(w, '}');
}
