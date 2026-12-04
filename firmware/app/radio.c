/* The CYW43439, started once (radio.h). */
#include "radio.h"

#include <stdio.h>

#include "pico/cyw43_arch.h"

bool radio_init(void)
{
    static bool s_done, s_ok;
    if (!s_done) {
        s_done = true;
        s_ok = cyw43_arch_init() == 0;
        if (!s_ok) {
            printf("[radio] CYW43439 init failed: no Wi-Fi or Bluetooth this boot\n");
        }
    }
    return s_ok;
}
