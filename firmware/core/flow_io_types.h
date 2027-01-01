/* The optical-flow input's data types, shared by flow_nav.h and log_rec.h. */
#ifndef FLOW_IO_TYPES_H
#define FLOW_IO_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "flow_link.h"

/* A trigger or strobe event. The Pico has no such pins since 2026-12-25; kept
 * for flow_nav.h's triggered timing and for logs recorded before that. */
enum {
    FLOW_EV_TRIGGER = 0, /* a trigger pulse started                          */
    FLOW_EV_GAP     = 1, /* the left-out pulse: t is when it would have been */
    FLOW_EV_STROBE  = 2, /* strobe edge; level = line level after the edge   */
};
typedef struct {
    uint64_t t_us;
    uint32_t seq;   /* trigger period count (TRIGGER, GAP), strobe edge count */
    uint8_t  kind;  /* FLOW_EV_*                                              */
    uint8_t  level;
} flow_event_t;

/* A link frame with a good CRC. */
typedef struct {
    uint64_t t_arrival_us; /* when it reached the Pico                            */
    uint8_t  type;         /* FLOW_MSG_*                                          */
    uint8_t  len;
    uint8_t  payload[FLOW_LINK_MAX_PAYLOAD];
} flow_frame_t;

#endif /* FLOW_IO_TYPES_H */
