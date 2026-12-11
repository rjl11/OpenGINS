// 8x8 SAD on the ESP32-P4's PIE SIMD unit (128-bit q registers).
//
// void sad8x8_pie_col(const uint8_t *a, const uint8_t *b, int n, uint32_t *out, int out_stride);
//   a:   the reference block, 64 bytes packed row after row, 16-byte aligned
//   b:   n + 7 rows of 8 bytes, packed, 8-byte aligned (one horizontal offset of the search area)
//   out: out[k * out_stride / 4] = SAD of a against rows k..k+7 of b, for k = 0..n-1
//
// |x - y| per byte is max(x, y) - min(x, y). The 16 differences are summed by multiply-accumulating
// them with a vector of ones into the XACC accumulator. PIE loads ignore the low address bits, so
// the alignment above is required, not just faster. PIE instructions only take x8-x15
// (s0, s1, a0-a5) as address and scalar registers, so a0 and a5 are reused as temporaries.

    .section .rodata
    .align 4
sad_ones:
    .fill 16, 1, 1

    .text
    .align 2
    .global sad8x8_pie_col
    .type sad8x8_pie_col, @function
sad8x8_pie_col:
    // The reference block stays in q3..q6, the ones in q7.
    esp.vld.128.ip  q3, a0, 16
    esp.vld.128.ip  q4, a0, 16
    esp.vld.128.ip  q5, a0, 16
    esp.vld.128.ip  q6, a0, 16
    la              a5, sad_ones
    esp.vld.128.ip  q7, a5, 0
    blez            a2, 2f
1:
    mv              a0, a1
    esp.zero.xacc

    esp.vld.l.64.ip q0, a0, 8
    esp.vld.h.64.ip q0, a0, 8
    esp.vmax.u8     q1, q3, q0
    esp.vmin.u8     q2, q3, q0
    esp.vsub.u8     q1, q1, q2
    esp.vmulas.u8.xacc q1, q7

    esp.vld.l.64.ip q0, a0, 8
    esp.vld.h.64.ip q0, a0, 8
    esp.vmax.u8     q1, q4, q0
    esp.vmin.u8     q2, q4, q0
    esp.vsub.u8     q1, q1, q2
    esp.vmulas.u8.xacc q1, q7

    esp.vld.l.64.ip q0, a0, 8
    esp.vld.h.64.ip q0, a0, 8
    esp.vmax.u8     q1, q5, q0
    esp.vmin.u8     q2, q5, q0
    esp.vsub.u8     q1, q1, q2
    esp.vmulas.u8.xacc q1, q7

    esp.vld.l.64.ip q0, a0, 8
    esp.vld.h.64.ip q0, a0, 8
    esp.vmax.u8     q1, q6, q0
    esp.vmin.u8     q2, q6, q0
    esp.vsub.u8     q1, q1, q2
    esp.vmulas.u8.xacc q1, q7

    esp.movx.r.xacc.l a5
    sw              a5, 0(a3)
    add             a3, a3, a4
    addi            a1, a1, 8
    addi            a2, a2, -1
    bnez            a2, 1b
2:
    ret
    .size sad8x8_pie_col, . - sad8x8_pie_col
