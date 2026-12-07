/*
 * RTCM 3 MSM epoch fix for the ZED-F9P (plans/gnss-ublox-f9p.md, "Bench
 * results"). The F9P closes an epoch of MSM observations only on the MSM
 * whose multiple-message bit (DF393) is 0. It doesn't decode NavIC (MSM
 * 1131-1137), so when a base ends its epochs with a NavIC MSM, as ours does
 * with 1137, the F9P never sees an epoch end and applies no corrections.
 *
 * This drops the NavIC MSMs and, when the one dropped ended the epoch, clears
 * DF393 on the last MSM kept (recomputing its CRC). To do that each MSM with
 * DF393 = 1 is held until the next frame says whether it was the last one;
 * the frames of one epoch come back to back, so the hold is short. A held
 * MSM that nothing follows within the flush age is sent as the end of its
 * epoch.
 *
 * Input: whole CRC-checked frames (as rtcm_frame.c delivers them). No
 * hardware calls: host-tested in firmware/tools/test_rtcm_msm.c.
 */
#ifndef RTCM_MSM_H
#define RTCM_MSM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RTCM_MSM_FRAME_MAX  (3u + 1023u + 3u)
#define RTCM_MSM_FLUSH_US   300000u

typedef void (*rtcm_msm_out_t)(void *ctx, const uint8_t *frame, size_t len);

typedef struct {
    uint8_t  held[RTCM_MSM_FRAME_MAX];
    size_t   held_len;      /* 0 = nothing held                             */
    uint64_t held_us;
    uint32_t dropped;       /* NavIC MSMs dropped                           */
    uint32_t epoch_ends;    /* DF393 cleared on a kept MSM                  */
} rtcm_msm_t;

void rtcm_msm_init(rtcm_msm_t *m);

/* One whole frame in; zero, one or two frames out through out(), in order. */
void rtcm_msm_push(rtcm_msm_t *m, const uint8_t *frame, size_t len, uint64_t now_us,
                   rtcm_msm_out_t out, void *ctx);

/* Sends a held MSM as the end of its epoch once it is older than max_age_us.
 * Call it from the poll loop. */
void rtcm_msm_flush(rtcm_msm_t *m, uint64_t now_us, uint64_t max_age_us, rtcm_msm_out_t out,
                    void *ctx);

/* True for MSM1..7 of any system (1071-1077, ..., 1131-1137). */
bool rtcm_msm_is_msm(unsigned type);

#ifdef __cplusplus
}
#endif

#endif /* RTCM_MSM_H */
