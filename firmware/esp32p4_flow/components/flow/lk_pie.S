// PIE SIMD kernels for the Lucas-Kanade tracker. A patch row is 16 int16 lanes (32 bytes, two q
// registers); patch buffers are 16-byte aligned with 16 lanes per row. Only x8-x15 (s0, s1, a0-a5)
// may be PIE operands. Behaviour relied on here is checked at boot (pie_probe.c, lk_pie_selftest).

    .text
    .align 2

// void lk_pie_sample16(const uint8_t *src, int stride, int rows, const int16_t w[4], int16_t *out)
// out[r][i] = (w0*s[r][i] >> 9) + (w1*s[r][i+1] >> 9) + (w2*s[r+1][i] >> 9) + (w3*s[r+1][i+1] >> 9)
// for i = 0..15: bilinear sampling with Q14 weights into 32 x grey. src may be unaligned; up to
// 32 bytes past the start of each row are read.
    .global lk_pie_sample16
    .type lk_pie_sample16, @function
lk_pie_sample16:
    esp.vldbc.16.ip q4, a3, 2
    esp.vldbc.16.ip q5, a3, 2
    esp.vldbc.16.ip q6, a3, 2
    esp.vldbc.16.ip q7, a3, 2
    li              a5, 9
    esp.movx.w.sar  a5
    blez            a2, 2f
1:
    // s[r][i]
    mv              a3, a0
    esp.ld.128.usar.ip q0, a3, 16
    esp.vld.128.ip  q1, a3, 0
    esp.src.q       q0, q0, q1
    esp.zero.q      q1
    esp.vzip.8      q0, q1
    esp.vmul.s16    q2, q0, q4
    esp.vmul.s16    q3, q1, q4
    // s[r][i+1]
    addi            a3, a0, 1
    esp.ld.128.usar.ip q0, a3, 16
    esp.vld.128.ip  q1, a3, 0
    esp.src.q       q0, q0, q1
    esp.zero.q      q1
    esp.vzip.8      q0, q1
    esp.vmul.s16    q0, q0, q5
    esp.vmul.s16    q1, q1, q5
    esp.vadd.s16    q2, q2, q0
    esp.vadd.s16    q3, q3, q1
    // s[r+1][i]
    add             a3, a0, a1
    esp.ld.128.usar.ip q0, a3, 16
    esp.vld.128.ip  q1, a3, 0
    esp.src.q       q0, q0, q1
    esp.zero.q      q1
    esp.vzip.8      q0, q1
    esp.vmul.s16    q0, q0, q6
    esp.vmul.s16    q1, q1, q6
    esp.vadd.s16    q2, q2, q0
    esp.vadd.s16    q3, q3, q1
    // s[r+1][i+1]
    add             a3, a0, a1
    addi            a3, a3, 1
    esp.ld.128.usar.ip q0, a3, 16
    esp.vld.128.ip  q1, a3, 0
    esp.src.q       q0, q0, q1
    esp.zero.q      q1
    esp.vzip.8      q0, q1
    esp.vmul.s16    q0, q0, q7
    esp.vmul.s16    q1, q1, q7
    esp.vadd.s16    q2, q2, q0
    esp.vadd.s16    q3, q3, q1

    esp.vst.128.ip  q2, a4, 16
    esp.vst.128.ip  q3, a4, 16
    add             a0, a0, a1
    addi            a2, a2, -1
    bnez            a2, 1b
2:
    ret
    .size lk_pie_sample16, . - lk_pie_sample16

// void lk_pie_sub16(const int16_t *a, const int16_t *b, int rows, int16_t *out): out = a - b
    .global lk_pie_sub16
    .type lk_pie_sub16, @function
lk_pie_sub16:
    blez            a2, 2f
1:
    esp.vld.128.ip  q0, a0, 16
    esp.vld.128.ip  q1, a1, 16
    esp.vsub.s16    q0, q0, q1
    esp.vst.128.ip  q0, a3, 16
    esp.vld.128.ip  q0, a0, 16
    esp.vld.128.ip  q1, a1, 16
    esp.vsub.s16    q0, q0, q1
    esp.vst.128.ip  q0, a3, 16
    addi            a2, a2, -1
    bnez            a2, 1b
2:
    ret
    .size lk_pie_sub16, . - lk_pie_sub16

// void lk_pie_dot16(const int16_t *a, const int16_t *b, int rows, int32_t out[2])
// Sum of a*b over rows x 16 lanes in the 40-bit XACC: out[0] = bits 0..31, out[1] = XACC_H.
    .global lk_pie_dot16
    .type lk_pie_dot16, @function
lk_pie_dot16:
    esp.zero.xacc
    blez            a2, 2f
1:
    esp.vld.128.ip  q0, a0, 16
    esp.vld.128.ip  q1, a1, 16
    esp.vmulas.s16.xacc q0, q1
    esp.vld.128.ip  q0, a0, 16
    esp.vld.128.ip  q1, a1, 16
    esp.vmulas.s16.xacc q0, q1
    addi            a2, a2, -1
    bnez            a2, 1b
2:
    esp.movx.r.xacc.l a5
    sw              a5, 0(a3)
    esp.movx.r.xacc.h a5
    sw              a5, 4(a3)
    ret
    .size lk_pie_dot16, . - lk_pie_dot16
