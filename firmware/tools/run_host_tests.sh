#!/bin/sh
# Builds and runs every host test of the firmware's platform-free code with
# the PC's gcc. Run from the repo root (temp/ is git-ignored). Stops at the
# first failure; exits 0 when every test passed.
#
#   sh firmware/tools/run_host_tests.sh
#
# Also checks that nothing under firmware/core/ includes a Pico SDK, lwIP,
# TinyUSB or CYW43 header (plans/teensy41-aio-port.md, "Code layout").
# CI runs this script (.github/workflows/build.yml).
set -e
mkdir -p temp
CC=${CC:-"gcc -O2 -Wall -Wextra"}
A=firmware/app
C=firmware/core
P="-I firmware/core/port -I firmware/tools/host"
T=firmware/tools
F9P=$C/drivers/ublox_f9p

# t NAME SOURCES...: build temp/NAME from the sources (and $INC), run it.
t() {
    name=$1; shift
    echo "== $name"
    rm -f "temp/$name" # a failed compile must not leave an old binary to run
    $CC $INC "$@" -lm -o "temp/$name"
    "temp/$name" $ARGS
}

INC="-I $C"
t test_imu_calib_fit    $T/test_imu_calib_fit.c $C/imu_calib_fit.c
t test_imu_calib_acc    $T/test_imu_calib_acc.c $C/imu_calib_acc.c $C/imu_calib_lsq.c
t test_imu_calib_mag    $T/test_imu_calib_mag.c $C/imu_calib_mag.c $C/imu_calib_lsq.c
t test_imu_calib_magchk $T/test_imu_calib_magchk.c $C/imu_calib_magchk.c
t test_imu_calib_rot    $T/test_imu_calib_rot.c $C/imu_calib_rot.c $C/imu_calib_lsq.c
t test_pole_aid         $T/test_pole_aid.c $C/pole_aid.c
t test_pole_mount       $T/test_pole_mount.c $C/pole_aid.c $C/pole_mount_fit.c $C/imu_calib_lsq.c
t test_ground_point     $T/test_ground_point.c $C/ground_point.c
t test_lidar_range      $T/test_lidar_range.c $C/lidar_range.c
t test_paogi            $T/test_paogi.c $C/paogi.c
t test_nmea_out         $T/test_nmea_out.c $C/nmea_out.c $C/paogi.c
t test_rtcm_frame       $T/test_rtcm_frame.c $C/rtcm_frame.c
t test_aog_pgn          $T/test_aog_pgn.c $C/aog_pgn.c $C/rtcm_src.c
t test_ntrip            $T/test_ntrip.c $C/ntrip_proto.c
t test_dns_query        $T/test_dns_query.c $C/dns_query.c
I0=$INC; INC="-g -fsanitize=address,undefined -I $C/upl"
t test_upl              $T/test_upl.c $C/upl/upl_auth.c $C/upl/upl_client.c $C/upl/upl_http.c
INC=$I0
t test_clock_sync       $T/test_clock_sync.c $C/clock_sync.c
t test_gnss_time        $T/test_gnss_time.c $C/gnss_time.c
t test_ntp_server       $T/test_ntp_server.c $C/ntp_server.c $C/gnss_time.c
t test_speed_ppm        $T/test_speed_ppm.c $C/speed_ppm.c
t test_imu_source       $T/test_imu_source.c $C/imu_source.c

INC="$P"
t test_port_pps         $T/test_port_pps.c firmware/core/port/port_pps_common.c

INC="-I firmware/tools/host/cpu_load -I $A -I $C"
t test_cpu_load         $T/test_cpu_load.c

INC="-I $C/drivers/um980"
t test_um980_bin        $T/test_um980_bin.c firmware/core/drivers/um980/um980_bin.c
INC="-I $C/drivers/um980 $P"
t test_um980_port       $T/test_um980_port.c $C/drivers/um980/um980.c $C/drivers/um980/um980_cfg.c \
                        $C/drivers/um980/um980_bin.c
INC="-I $C/drivers/tm210"
t test_tm210_ep         $T/test_tm210_ep.c firmware/core/drivers/tm210/tm210_ep.c
INC="-I $C -I $C/drivers/ism330"
t test_ism330_fifo      $T/test_ism330_fifo.c firmware/core/drivers/ism330/ism330_fifo.c

INC="-I $C $P -I common"
t test_settings         $T/test_settings.c $C/settings.c $C/rtcm_src.c $T/host/flash_rec_host.c
CW="$T/test_config_web.c $C/web/config_web.c $C/web/jsonw.c $C/settings.c $C/rtcm_src.c $T/host/flash_rec_host.c"
INC="$INC -I $C/web -DAPP_WEB_MODE=1"
t test_config_web       $CW
# The same on a unit with a choice of address and the log upload (the ESP32 port).
INC="$INC -DAPP_ETH_DHCP=1 -DAPP_WIFI_STATIC=1 -DAPP_UPLOAD=1"
t test_settings_addr    $T/test_settings.c $C/settings.c $C/rtcm_src.c $T/host/flash_rec_host.c
t test_config_web_addr  $CW

INC="-I $C/web"
t test_jsonw            $T/test_jsonw.c $C/web/jsonw.c

INC="-I $F9P"
t test_ubx              $T/test_ubx.c $F9P/ubx.c
INC="-I $C -I $F9P"
t test_rtcm_msm         $T/test_rtcm_msm.c $F9P/rtcm_msm.c $C/rtcm_frame.c

# The GNSS / IMU glue and the best position, with the drivers' types.
INC="-I $C -I $C/drivers/um980 -I $C/drivers/tm210 $P -I common"
t test_ins_glue         $T/test_ins_glue.c $C/ins_glue.c
t test_position         $T/test_position.c $C/position.c $C/ins_glue.c $C/settings.c $C/rtcm_src.c                         $C/ground_point.c $C/lidar_range.c $T/host/flash_rec_host.c
t test_log_rec          $T/test_log_rec.c $C/log_rec.c
t test_log_end          $T/test_log_end.c $C/log_end.c $C/log_rec.c
t test_log_fan          $T/test_log_fan.c $C/log_fan.c $C/log_rec.c

# The main unit <-> network coprocessor link (plans/coprocessor-split.md).
INC="-I $C/link -I $C"
t test_link             $T/test_link.c $C/link/link.c $C/link/link_cobs.c $C/link/link_soak.c \
                        $C/link/link_time.c $C/link/link_blob.c $C/rtcm_frame.c

INC="-I $C -I common"
t test_front_link       $T/test_front_link.c $C/front_link.c $C/clock_sync.c
INC="-I $C -I common"
t test_flow_nav         $C/flow_nav.c $T/test_flow_nav.c
t test_front_imu        $C/front_imu.c $T/test_front_imu.c
INC="-I common"
t test_flow_link        $T/test_flow_link.c

INC="-I $C $P"
ARGS=geoid/SWEN17_RH2000.txt
t test_geoid            $T/test_geoid.c $C/geoid.c $C/geoid_grid.c
ARGS=

# The filter logic with INSLIB (as firmware/tools/inslib_replay.sh builds it).
I=external/INSLIB
INC="-std=gnu11 -DKALMAN_MAX_STATE_SIZE=18 -DKALMAN_MAX_NOISE_SIZE=24 -I $I/src -I $C $P"
t test_nav_filter       $T/test_nav_filter.c $C/nav_filter.c $C/pole_aid.c     $I/src/ins.c $I/src/ahrs.c $I/src/baro_alt.c $I/src/nav_suite.c $I/src/geodetic_toolbox.c     $I/src/magnetic_model.c $I/src/log.c $I/src/linalg.c $I/src/kalman_udu.c     $I/src/miniblas.c > temp/test_nav_filter.log 2>&1 || { tail -20 temp/test_nav_filter.log; exit 1; }
echo "== test_nav_filter (INSLIB warnings in temp/test_nav_filter.log)"; tail -1 temp/test_nav_filter.log

echo "== core include check"
if [ -d firmware/core ]; then
    bad=$(grep -rlE '#include *"(pico|hardware|lwip|cyw43)/|#include *"(tusb|cyw43)' firmware/core || true)
    if [ -n "$bad" ]; then
        echo "SDK headers included under firmware/core:" >&2
        echo "$bad" >&2
        exit 1
    fi
fi
echo "all host tests passed"
