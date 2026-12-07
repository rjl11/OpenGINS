/*
 * flow_io: the Pico's side of the optical-flow hardware link
 * (plans/optical-flow-aiding.md, common/flow_link.h), without any flow
 * processing yet:
 *
 *  - camera trigger: a PWM pulse train at a fixed rate on one GPIO, with one
 *    pulse left out every FLOW_LINK_GAP_PERIOD so the Pi can align its frame
 *    count. Each pulse's rising edge time is computed from the PWM counter
 *    in the wrap interrupt, so it is exact to the counter tick.
 *  - strobe: both edges of the camera's strobe output (active low),
 *    timestamped in the GPIO interrupt.
 *  - link: a receive-only PIO UART into a DMA ring; frames are checked with
 *    the link CRC and handed out with their arrival time.
 *
 * The interrupt handlers are in SRAM. Core 0 only, one instance.
 */
#ifndef FLOW_IO_H
#define FLOW_IO_H

#include <stdbool.h>
#include <stdint.h>

#include "flow_io_types.h"

/* Returns false if no PIO state machine or DMA channel was free (the link is
 * then off; trigger and strobe still run). */
bool flow_io_init(const flow_io_config_t *cfg);

/* Stops the trigger pulses and the strobe interrupt (no camera fitted), or
 * starts them again. The link keeps receiving. */
void flow_io_set_enabled(bool on);

/* Oldest trigger/strobe event; false if none. */
bool flow_io_pop_event(flow_event_t *e);

/* Reads the link ring; returns true with the next good frame. Call until it
 * returns false. */
bool flow_io_poll_frame(flow_frame_t *f);

void flow_io_stats(flow_io_stats_t *out);

#endif /* FLOW_IO_H */
