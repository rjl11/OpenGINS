/* The PPS edge counter shared by every platform (port_pps.h). In SRAM on
 * the Pico (firmware/link/default_text_excludes.incl): port_pps_edge() runs
 * in the edge interrupt. */
#include "port_pps.h"

#include "port.h"

static volatile uint64_t s_pps_t_us;
static volatile uint32_t s_pps_count;

void port_pps_edge(uint64_t t_us)
{
    s_pps_t_us = t_us;
    s_pps_count++;
}

uint32_t port_pps_read(uint64_t *t_us)
{
    port_irq_t s = port_irq_save();
    uint32_t n = s_pps_count;
    if (n != 0) {
        *t_us = s_pps_t_us;
    }
    port_irq_restore(s);
    return n;
}
