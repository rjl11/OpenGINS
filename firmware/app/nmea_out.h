/*
 * $GNGGA and $GNRMC for SW Maps over Bluetooth (plans/rtcm-over-bluetooth.md),
 * written from the same fields as $PAOGI (paogi_fill(), paogi.h), so the
 * position (the pole tip when the antenna height is set), the quality (6
 * while the filter runs on with no fresh receiver position), the time and the
 * empty-when-unknown rules are the same. SW Maps then runs with an antenna
 * height of 0. Pure C, host-tested in firmware/tools/test_nmea_out.c.
 *
 *   $GNGGA,time,lat,N/S,lon,E/W,quality,sats,hdop,alt,M,sep,M,age,*hh
 *   $GNRMC,time,A/V,lat,N/S,lon,E/W,knots,course,ddmmyy,,,mode*hh
 *   $GNGST,time,,major,minor,orient,sd_lat,sd_lon,sd_alt*hh
 *
 * The RMC mode (NMEA 2.3) follows the quality: N none, A single, D DGPS,
 * R RTK fixed, F float, E dead reckoning. The reference station ID in GGA
 * is left empty.
 *
 * GST carries the position's 1-sigma in metres (the filter's own, plus the
 * tilt uncertainty for the pole tip, or the receiver's while it is the
 * source): the error ellipse is taken as north-south / east-west (its
 * orientation 0 or 90 degrees), and the RMS of the pseudorange residuals,
 * which we don't have, is left empty. All empty without a 1-sigma.
 */
#ifndef NMEA_OUT_H
#define NMEA_OUT_H

#include <stddef.h>

#include "paogi.h"

#define NMEA_OUT_MAX 128

/* Each writes one sentence with its checksum and "\r\n" into buf,
 * NUL-terminated. Returns its length, or 0 if cap is too small
 * (NMEA_OUT_MAX is enough). */
size_t nmea_out_gga(const paogi_fix_t *f, char *buf, size_t cap);
size_t nmea_out_rmc(const paogi_fix_t *f, char *buf, size_t cap);
size_t nmea_out_gst(const paogi_fix_t *f, char *buf, size_t cap);

#endif
