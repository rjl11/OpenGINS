/* The PPS edge interrupt on the Pico (port_pps.h). */
#include "port_pps.h"

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "pico/time.h"

static int s_pin = -1;

/* In SRAM, so the edge timestamp doesn't wait on an XIP cache miss. The
 * name is one of check_ram_path.py's roots. */
static void __not_in_flash_func(pps_irq)(void)
{
    if (gpio_get_irq_event_mask((unsigned)s_pin) & GPIO_IRQ_EDGE_RISE) {
        gpio_acknowledge_irq((unsigned)s_pin, GPIO_IRQ_EDGE_RISE);
        port_pps_edge(time_us_64());
    }
}

bool port_pps_init(int pin)
{
    if (pin < 0 || s_pin >= 0) {
        return pin >= 0 && pin == s_pin;
    }
    s_pin = pin;
    gpio_init((unsigned)pin);
    gpio_set_dir((unsigned)pin, GPIO_IN);
    gpio_pull_down((unsigned)pin); /* no edges from an unconnected pin */
    gpio_acknowledge_irq((unsigned)pin, GPIO_IRQ_EDGE_RISE);
    gpio_add_raw_irq_handler((unsigned)pin, pps_irq);
    gpio_set_irq_enabled((unsigned)pin, GPIO_IRQ_EDGE_RISE, true);
    irq_set_enabled(IO_IRQ_BANK0, true);
    return true;
}
