// PIE SIMD kernels for the Shi-Tomasi feature detection: one image row at a time, 16 int16 lanes
// per chunk (two q registers). Row buffers are 16-byte aligned. Only x8-x15 (s0, s1, a0-a5) may be
// PIE operands. Checked against C at boot (lk_pie_selftest).

    .text
    .align 2

// Loads the 16 bytes at a5 (any alignment) widened to int16: q0 = bytes 0..7, q1 = bytes 8..15.
.macro LOAD16_WIDE
    esp.ld.128.usar.ip q0, a5, 16
    esp.vld.128.ip  q1, a5, 0
    esp.src.q       q0, q0, q1
    esp.zero.q      q1
    esp.vzip.8      q0, q1
.endm

// Same into q2, q3.
.macro LOAD16_WIDE_23
    esp.ld.128.usar.ip q2, a5, 16
    esp.vld.128.ip  q3, a5, 0
    esp.src.q       q2, q2, q3
    esp.zero.q      q3
    esp.vzip.8      q2, q3
.endm

// void det_pie_grad(const uint8_t *row, int stride, int nchunks, int16_t *dx, int16_t *dy)
// dx[i] = row[i+1] - row[i-1], dy[i] = row[i+stride] - row[i-stride], for i < 16 * nchunks.
    .global det_pie_grad
    .type det_pie_grad, @function
det_pie_grad:
    blez            a2, 2f
1:
    addi            a5, a0, -1
    LOAD16_WIDE
    addi            a5, a0, 1
    LOAD16_WIDE_23
    esp.vsub.s16    q2, q2, q0
    esp.vsub.s16    q3, q3, q1
    esp.vst.128.ip  q2, a3, 16
    esp.vst.128.ip  q3, a3, 16

    sub             a5, a0, a1
    LOAD16_WIDE
    add             a5, a0, a1
    LOAD16_WIDE_23
    esp.vsub.s16    q2, q2, q0
    esp.vsub.s16    q3, q3, q1
    esp.vst.128.ip  q2, a4, 16
    esp.vst.128.ip  q3, a4, 16

    addi            a0, a0, 16
    addi            a2, a2, -1
    bnez            a2, 1b
2:
    ret
    .size det_pie_grad, . - det_pie_grad

// void det_pie_prod3(const int16_t *dx, const int16_t *dy, int nchunks, int16_t *xx, int16_t *xy, int16_t *yy)
// xx = dx*dx >> 5, xy = dx*dy >> 5, yy = dy*dy >> 5 (floor). |values| <= 2032, so a 3x3 sum fits int16.
    .global det_pie_prod3
    .type det_pie_prod3, @function
det_pie_prod3:
    blez            a2, 2f
    // All of a0-a5 hold arguments, so s0 (callee-saved) carries the shift into SAR.
    addi            sp, sp, -16
    sw              s0, 0(sp)
    li              s0, 5
    esp.movx.w.sar  s0
    lw              s0, 0(sp)
    addi            sp, sp, 16
    slli            a2, a2, 1      // two halves per chunk
1:
    esp.vld.128.ip  q0, a0, 16
    esp.vld.128.ip  q1, a1, 16
    esp.vmul.s16    q2, q0, q0
    esp.vst.128.ip  q2, a3, 16
    esp.vmul.s16    q2, q0, q1
    esp.vst.128.ip  q2, a4, 16
    esp.vmul.s16    q2, q1, q1
    esp.vst.128.ip  q2, a5, 16
    addi            a2, a2, -1
    bnez            a2, 1b
2:
    ret
    .size det_pie_prod3, . - det_pie_prod3

// void det_pie_hsum3(const int16_t *in, int nchunks, int16_t *out): out[i] = in[i-1] + in[i] + in[i+1].
// in[-1] and in[16 * nchunks] must be readable.
    .global det_pie_hsum3
    .type det_pie_hsum3, @function
det_pie_hsum3:
    blez            a1, 2f
    slli            a1, a1, 1
1:
    addi            a5, a0, -2
    esp.ld.128.usar.ip q0, a5, 16
    esp.vld.128.ip  q1, a5, 0
    esp.src.q       q0, q0, q1     // in[i-1]
    addi            a5, a0, 2
    esp.ld.128.usar.ip q2, a5, 16
    esp.vld.128.ip  q1, a5, 0
    esp.src.q       q2, q2, q1     // in[i+1]
    esp.vld.128.ip  q1, a0, 16     // in[i]
    esp.vadd.s16    q0, q0, q2
    esp.vadd.s16    q0, q0, q1
    esp.vst.128.ip  q0, a2, 16
    addi            a1, a1, -1
    bnez            a1, 1b
2:
    ret
    .size det_pie_hsum3, . - det_pie_hsum3

// void det_pie_add3(const int16_t *a, const int16_t *b, const int16_t *c, int nchunks, int16_t *out)
    .global det_pie_add3
    .type det_pie_add3, @function
det_pie_add3:
    blez            a3, 2f
    slli            a3, a3, 1
1:
    esp.vld.128.ip  q0, a0, 16
    esp.vld.128.ip  q1, a1, 16
    esp.vld.128.ip  q2, a2, 16
    esp.vadd.s16    q0, q0, q1
    esp.vadd.s16    q0, q0, q2
    esp.vst.128.ip  q0, a4, 16
    addi            a3, a3, -1
    bnez            a3, 1b
2:
    ret
    .size det_pie_add3, . - det_pie_add3
