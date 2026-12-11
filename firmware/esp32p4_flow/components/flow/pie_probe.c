#include "pie_probe.h"

#include <stdint.h>
#include <stdio.h>

void pie_probe_src(const uint8_t *p, uint8_t out[16]);
void pie_probe_zip(const uint8_t in[16], uint8_t out[32]);
void pie_probe_vmul(const int16_t a[8], const int16_t b[8], int sar, int16_t out[8]);
void pie_probe_xacc(const int16_t a[8], const int16_t b[8], int32_t out[2]);

void pie_probe_print(void)
{
    static uint8_t buf[64] __attribute__((aligned(16)));
    static uint8_t out[32] __attribute__((aligned(16)));
    static int16_t a[8] __attribute__((aligned(16))) = {1, -2, 300, -400, 16384, 255, -255, 7};
    static int16_t b[8] __attribute__((aligned(16))) = {3, 5, 100, 100, 255, 16384, 16384, -9};
    static int16_t m[8] __attribute__((aligned(16)));
    static int32_t x[2];

    for (int i = 0; i < 64; i++) buf[i] = (uint8_t)i;
    for (int off = 0; off < 16; off += 5) {
        pie_probe_src(buf + off, out);
        printf("probe src off %2d:", off);
        for (int i = 0; i < 16; i++) printf(" %d", out[i]);
        printf("\n");
    }
    for (int i = 0; i < 16; i++) buf[i] = (uint8_t)(200 + i);
    pie_probe_zip(buf, out);
    printf("probe zip:");
    for (int i = 0; i < 32; i++) printf(" %d", out[i]);
    printf("\n");
    for (int sar = 0; sar <= 9; sar += 9) {
        pie_probe_vmul(a, b, sar, m);
        printf("probe vmul sar %d:", sar);
        for (int i = 0; i < 8; i++) printf(" %d", m[i]);
        printf("\n");
    }
    pie_probe_xacc(a, b, x);
    long long want = 0;
    for (int i = 0; i < 8; i++) want += (long long)a[i] * b[i];
    printf("probe xacc: lo %ld hi %ld (want %lld)\n", (long)x[0], (long)x[1], want);
}
