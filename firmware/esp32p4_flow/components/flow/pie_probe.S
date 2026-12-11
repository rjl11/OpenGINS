// Small PIE probes, run once at boot, to pin down instruction behaviour the kernels rely on.
// Only x8-x15 (s0, s1, a0-a5) may be used as PIE operands.

    .text
    .align 2

// void pie_probe_src(const uint8_t *p, uint8_t out[16]): unaligned 16-byte load via USAR + SRC.Q.
    .global pie_probe_src
pie_probe_src:
    esp.ld.128.usar.ip q0, a0, 16
    esp.vld.128.ip     q1, a0, 0
    esp.src.q          q2, q0, q1
    esp.vst.128.ip     q2, a1, 0
    ret

// void pie_probe_zip(const uint8_t in[16], uint8_t out[32]): VZIP.8 of in with zeros.
    .global pie_probe_zip
pie_probe_zip:
    esp.vld.128.ip q0, a0, 0
    esp.zero.q     q1
    esp.vzip.8     q0, q1
    esp.vst.128.ip q0, a1, 16
    esp.vst.128.ip q1, a1, 0
    ret

// void pie_probe_vmul(const int16_t a[8], const int16_t b[8], int sar, int16_t out[8])
    .global pie_probe_vmul
pie_probe_vmul:
    esp.movx.w.sar a2
    esp.vld.128.ip q0, a0, 0
    esp.vld.128.ip q1, a1, 0
    esp.vmul.s16   q2, q0, q1
    esp.vst.128.ip q2, a3, 0
    ret

// void pie_probe_xacc(const int16_t a[8], const int16_t b[8], int32_t out[2]): sum a*b in XACC.
    .global pie_probe_xacc
pie_probe_xacc:
    esp.zero.xacc
    esp.vld.128.ip     q0, a0, 0
    esp.vld.128.ip     q1, a1, 0
    esp.vmulas.s16.xacc q0, q1
    esp.movx.r.xacc.l  a5
    sw                 a5, 0(a2)
    esp.movx.r.xacc.h  a5
    sw                 a5, 4(a2)
    ret
