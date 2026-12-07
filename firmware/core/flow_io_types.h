/* The flow_io driver's data types (drivers/flow_io/flow_io.h), on their own
 * so the flow processing in firmware/core (flow_nav.h) needs no Pico header. */
#ifndef FLOW_IO_TYPES_H
#define FLOW_IO_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "flow_link.h"

typedef struct {
    int      rx_pin;      /* PIO UART RX, or -1                         */
    int      trigger_pin; /* PWM trigger output, or -1                  */
    int      strobe_pin;  /* strobe input, or -1                        */
    uint32_t trigger_hz;  /* pulse rate                                 */
    uint32_t trigger_us;  /* pulse width                                */
    uint32_t baud;        /* link baud, FLOW_LINK_BAUD                  */
} flow_io_config_t;

/* A trigger or strobe event. */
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
    uint64_t t_arrival_us; /* when its last byte was seen in the ring (poll time) */
    uint8_t  type;         /* FLOW_MSG_*                                          */
    uint8_t  len;
    uint8_t  payload[FLOW_LINK_MAX_PAYLOAD];
} flow_frame_t;

typedef struct {
    uint32_t triggers, gaps, strobe_edges;
    uint32_t frames, crc_errors, bad_version, long_frames;
    uint32_t event_overflows, rx_overflows;
    uint32_t rx_bytes;
} flow_io_stats_t;

#endif /* FLOW_IO_TYPES_H */
