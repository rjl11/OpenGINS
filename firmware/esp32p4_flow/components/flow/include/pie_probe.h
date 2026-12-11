// Prints what a few PIE instructions do on this chip (unaligned load, zip, 16-bit multiply,
// XACC dot product), so the SIMD kernels can be checked against observed behaviour.
#pragma once

void pie_probe_print(void);
