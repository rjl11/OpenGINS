# OpenGINS firmware: sensor bring-up + INSLIB nav_suite demo, bare metal.
#
# The build is the pair of plans/coprocessor-split.md: a Pico 2 main unit
# (sensors, filter, SD, USB) and a Pico 2 W network coprocessor (web page,
# Wi-Fi, Bluetooth, NTRIP, NTP, the network update). One build folder makes
# both (PICO_SDK_PATH set; options, flashing and small build hosts in
# BUILDING.md):
#   cmake -S firmware -B firmware/build -G Ninja
#   ninja -C firmware/build
# Output: firmware/build/app.uf2 (main unit), firmware/build/coproc.uf2
# (coprocessor, built in firmware/build/coproc for the pico2_w), and their
# .elf files for SWD. The one-board builds (APP_ROLE=all) are out of scope
# for now and no longer checked.

cmake_minimum_required(VERSION 3.13)

# Board (plans/pico-variants-and-options.md): pico2_w (CYW43439: Wi-Fi web
# page, Bluetooth) or pico2 (no radio: the W5500 is required and always
# on). The SDK reads PICO_BOARD in pico_sdk_init().
set(PICO_BOARD pico2 CACHE STRING "Board: pico2 (main unit) or pico2_w (the coprocessor's sub-build)")
set_property(CACHE PICO_BOARD PROPERTY STRINGS pico2_w pico2)
if(PICO_BOARD STREQUAL "pico2_w")
    set(APP_BOARD_HAS_WIFI 1)
elseif(PICO_BOARD STREQUAL "pico2")
    set(APP_BOARD_HAS_WIFI 0)
else()
    message(FATAL_ERROR "PICO_BOARD must be pico2_w or pico2, not '${PICO_BOARD}'")
endif()
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Ethernet: the W5500 (eth.c, drivers/w5500), or on the main unit of the
# split eth_link.c (its pins are the link; the W5500 is on the coprocessor's
# SPI1 and eth_link.c reports it). Placed below, once APP_NET_COPROC is known.

# Role (plans/coprocessor-split.md): all = one board does everything (as
# before); main = a plain Pico 2 as the main unit with a network
# coprocessor on GP16-21 (the link, app/link_main.c): the pages, Wi-Fi and
# later the W5500, Bluetooth, NTRIP and OTA run on the coprocessor, and
# web.h is implemented over the link (app/web/web_link.c). Phase 1: no
# NTRIP, Ethernet, OTA or network console on the main unit yet.
set(APP_ROLE main CACHE STRING "Role: main (with a network coprocessor) or all (one board, out of scope for now)")
set_property(CACHE APP_ROLE PROPERTY STRINGS all main)
if(APP_ROLE STREQUAL "main")
    if(NOT PICO_BOARD STREQUAL "pico2")
        message(FATAL_ERROR "APP_ROLE=main is a plain Pico 2: use -DPICO_BOARD=pico2")
    endif()
    set(APP_NET_COPROC 1)
elseif(APP_ROLE STREQUAL "all")
    set(APP_NET_COPROC 0)
else()
    message(FATAL_ERROR "APP_ROLE must be all or main, not '${APP_ROLE}'")
endif()

include(pico_sdk_import.cmake)

project(opengins C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

# System clock 266 MHz instead of the RP2350's rated 150 MHz (an overclock).
# The SDK's runtime_init_clocks() sets it at boot from these values, before
# any driver reads clock_get_hz(), so the UART, I2C, PWM and PIO dividers and
# the CPU load meter follow it. Set for the whole project, not only app,
# because the driver libraries compile their own copies of SDK sources.
# PLL: 12 MHz x 133 = 1596 MHz VCO (limit 1600), / 6 / 1 = 266 MHz. The core
# voltage is raised from 1.10 V to 1.20 V first. On the Pico 2 W the CYW43 PIO SPI divider goes from 2 to 3, so the
# Wi-Fi chip's clock stays at 44 MHz (its limit is 50 MHz; 2 would give 66.5 MHz). USB and
# the ADC run from the USB PLL and the timer from clk_ref, so they don't move.
add_compile_definitions(
    SYS_CLK_MHZ=266
    PLL_SYS_VCO_FREQ_HZ=1596000000
    PLL_SYS_POSTDIV1=6
    PLL_SYS_POSTDIV2=1
    SYS_CLK_VREG_VOLTAGE_AUTO_ADJUST=1
    SYS_CLK_VREG_VOLTAGE_MIN=VREG_VOLTAGE_1_20
)
if(APP_BOARD_HAS_WIFI)
    add_compile_definitions(CYW43_PIO_CLOCK_DIV_INT=3)
endif()

add_subdirectory(port/pico)
add_subdirectory(drivers/uart_dma)
add_subdirectory(drivers/bmp581)
add_subdirectory(drivers/ism330dhcx)
add_subdirectory(drivers/tfluna)
add_subdirectory(drivers/inslib)
add_subdirectory(drivers/pulse_in)
add_subdirectory(drivers/flow_io)
add_subdirectory(drivers/w5500)
add_subdirectory(drivers/sd_card)

add_executable(app
    app/main.c
    app/die_temp.c
    app/mem_stats.c
    app/nav_core1.c
    core/nav_filter.c
    core/gnss_rx.c
    core/settings.c
    port/pico/flash_rec.c
    core/imu_calib.c
    core/imu_calib_fit.c
    core/imu_calib_acc.c
    core/imu_calib_lsq.c
    core/imu_calib_mag.c
    core/imu_calib_magchk.c
    core/imu_calib_rot.c
    app/field_io.c
    core/speed_ppm.c
    core/flow_nav.c
    core/front_imu.c
    core/geoid.c
    core/geoid_grid.c
    core/ground_point.c
    core/imu_source.c
    core/ins_glue.c
    core/nav_params.c
    core/position.c
    core/lidar_range.c
    core/pole_aid.c
    core/pole_mount.c
    core/pole_mount_fit.c
    app/usb_log.c
    core/log_fan.c
    app/sd_log.c
    core/log_rec.c
    core/paogi.c
    core/nmea_out.c
    core/rtcm_frame.c
    core/rtcm_src.c
    core/aog_pgn.c
    core/clock_sync.c
    core/gnss_time.c
    core/front_link.c
    app/reset_reason.c
    app/fault_guard.c
    app/roof_imu.c
    core/drivers/tm210/tm210.c
    core/drivers/tm210/tm210_ep.c
    core/drivers/um980/um980.c
    core/drivers/um980/um980_cfg.c
    core/drivers/um980/um980_bin.c
    core/drivers/ublox_f9p/ublox_f9p.c
    core/drivers/ublox_f9p/ubx.c
    core/drivers/ublox_f9p/rtcm_msm.c
)

# firmware/core: the platform-free code shared with the Teensy port
# (plans/teensy41-aio-port.md, "Code layout"); core/port and port/pico come
# with the port library.
target_include_directories(app PRIVATE
    app
    core
    core/drivers/tm210
    core/drivers/um980
    core/drivers/ublox_f9p
)

# Firmware version for /status.json and the USB banner: git describe and the
# commit date, regenerated at every build but rewritten only when it changes
# (tools/fw_version.cmake), so a build with nothing new relinks nothing.
set(FW_VERSION_C ${CMAKE_CURRENT_BINARY_DIR}/generated/fw_version.c)
add_custom_target(fw_version
    COMMAND ${CMAKE_COMMAND} -DSRC=${CMAKE_CURRENT_LIST_DIR} -DOUT=${FW_VERSION_C}
            -P ${CMAKE_CURRENT_LIST_DIR}/tools/fw_version.cmake
    BYPRODUCTS ${FW_VERSION_C}
    COMMENT "Firmware version from git")
target_sources(app PRIVATE ${FW_VERSION_C})
add_dependencies(app fw_version)

target_compile_options(app PRIVATE -Wall -Wextra)

# The board, for the status and the settings (core/app_config.h).
if(APP_NET_COPROC)
    target_sources(app PRIVATE app/eth_link.c) # the coprocessor's W5500
else()
    # The NTP server and the network console: on the split the
    # coprocessor's (co_ntp.c, co_front.c).
    target_sources(app PRIVATE app/eth.c app/net_console.c core/ntp_server.c)
    target_link_libraries(app PRIVATE w5500)
endif()

target_compile_definitions(app PRIVATE
    APP_BOARD_HAS_WIFI=${APP_BOARD_HAS_WIFI}
    APP_NET_COPROC=${APP_NET_COPROC}
    "APP_BOARD_NAME=\"${PICO_BOARD}\"")

# GNSS antenna mode default: single (UM980, or UM982 with the slave antenna
# off) or dual (UM982 with heading). See core/app_config.h.
set(GNSS_ANTENNA_MODE single CACHE STRING "GNSS antenna mode default: single or dual")
set_property(CACHE GNSS_ANTENNA_MODE PROPERTY STRINGS single dual)
if(GNSS_ANTENNA_MODE STREQUAL "dual")
    target_compile_definitions(app PRIVATE APP_GNSS_ANTENNA_MODE=1)
elseif(GNSS_ANTENNA_MODE STREQUAL "single")
    target_compile_definitions(app PRIVATE APP_GNSS_ANTENNA_MODE=0)
else()
    message(FATAL_ERROR "GNSS_ANTENNA_MODE must be single or dual, not '${GNSS_ANTENNA_MODE}'")
endif()

# Platform default (plans/imu-auto-calibration.md, "Gates per platform"): when
# the GNSS course over ground counts as a heading. The web page can override
# it; applied at reboot.
set(PLATFORM pole CACHE STRING "Platform default: tractor, pole, multirotor or fixed_wing")
set_property(CACHE PLATFORM PROPERTY STRINGS tractor pole multirotor fixed_wing)
if(PLATFORM STREQUAL "tractor")
    target_compile_definitions(app PRIVATE APP_PLATFORM=0)
elseif(PLATFORM STREQUAL "pole")
    target_compile_definitions(app PRIVATE APP_PLATFORM=1)
elseif(PLATFORM STREQUAL "multirotor")
    target_compile_definitions(app PRIVATE APP_PLATFORM=2)
elseif(PLATFORM STREQUAL "fixed_wing")
    target_compile_definitions(app PRIVATE APP_PLATFORM=3)
else()
    message(FATAL_ERROR "PLATFORM must be tractor, pole, multirotor or fixed_wing, not '${PLATFORM}'")
endif()

# Wi-Fi and the web server (plans/web-config-server.md, "When Wi-Fi runs").
# always: Wi-Fi and the web server from boot (the development default).
# switch: only when GPIO22 is pulled to GND at boot (production).
# off: no Wi-Fi code linked in.
# On a pico2 there is no Wi-Fi: always serves the pages over the W5500 (lwIP
# on MACRAW, needs ETH_STACK=lwip, plans/pico-variants-and-options.md), off
# builds no page (a test build: the unit then can't be configured); switch
# is refused, since there is no radio to keep off.
set(WEB_MODE always CACHE STRING "Web server: always, switch or off")
set_property(CACHE WEB_MODE PROPERTY STRINGS always switch off)
set(WIFI_STA_SSID "MyWiFi" CACHE STRING "Wi-Fi network to join")
set(WIFI_STA_PASSWORD "" CACHE STRING "Wi-Fi password; empty for an open network")
# auto: station, open AP OpenGINS if not joined within 30 s of boot.
# sta: station only. ap: open AP from boot.
set(WIFI_MODE auto CACHE STRING "Wi-Fi network mode: auto, sta or ap")
set_property(CACHE WIFI_MODE PROPERTY STRINGS auto sta ap)
if(WIFI_MODE STREQUAL "auto")
    set(APP_WIFI_MODE_VALUE 0)
elseif(WIFI_MODE STREQUAL "sta")
    set(APP_WIFI_MODE_VALUE 1)
elseif(WIFI_MODE STREQUAL "ap")
    set(APP_WIFI_MODE_VALUE 2)
else()
    message(FATAL_ERROR "WIFI_MODE must be auto, sta or ap, not '${WIFI_MODE}'")
endif()
if(APP_NET_COPROC AND NOT WEB_MODE STREQUAL "always")
    message(FATAL_ERROR "APP_ROLE=main serves its pages through the coprocessor: WEB_MODE must be always")
endif()
if(NOT APP_BOARD_HAS_WIFI AND NOT APP_NET_COPROC AND WEB_MODE STREQUAL "switch")
    message(FATAL_ERROR "PICO_BOARD=pico2 has no Wi-Fi to switch: WEB_MODE must be always (the pages on the W5500) or off")
endif()
if(WEB_MODE STREQUAL "always" OR WEB_MODE STREQUAL "switch")
    if(WEB_MODE STREQUAL "always")
        set(APP_WEB_MODE_VALUE 1)
    else()
        set(APP_WEB_MODE_VALUE 2)
    endif()
    if(APP_NET_COPROC)
        # web.h over the link; the coprocessor serves the pages.
        # NTRIP, Bluetooth and the UDP broadcasts on the coprocessor too
        # (Phase 2): ntrip.h and bt_nus.h over the link (app/svc_link.c).
        target_sources(app PRIVATE app/web/web_link.c core/web/jsonw.c core/web/config_web.c
            app/link_main.c core/link/link.c core/link/link_cobs.c core/link/link_blob.c
            app/svc_link.c app/console_link.c app/ntrip_view.c
            core/ntrip_proto.c) # its state and category names only
        target_include_directories(app PRIVATE core/link app/bt)
        target_link_libraries(app PRIVATE link_pio)
        target_compile_definitions(app PRIVATE
            APP_WEB_MODE=${APP_WEB_MODE_VALUE}
            APP_WIFI_MODE=${APP_WIFI_MODE_VALUE}
            "APP_WIFI_STA_SSID=\"${WIFI_STA_SSID}\""
            "APP_WIFI_STA_PASSWORD=\"${WIFI_STA_PASSWORD}\"")
    else()
    target_sources(app PRIVATE app/web/web.c core/web/jsonw.c core/web/config_web.c)
    # The NTRIP client on the same lwIP (plans/ntrip-client.md); on a
    # pico2_w also over the W5500's own TCP (ntrip_net_w5500.c, Phase 3;
    # empty on a pico2, where the W5500 is an lwIP netif).
    target_sources(app PRIVATE app/ntrip.c app/ntrip_view.c app/ntrip_net_lwip.c app/ntrip_net_w5500.c
        core/ntrip_proto.c core/dns_query.c)
    target_compile_definitions(app PRIVATE
        APP_WEB_MODE=${APP_WEB_MODE_VALUE}
        APP_WIFI_MODE=${APP_WIFI_MODE_VALUE}
        "APP_WIFI_STA_SSID=\"${WIFI_STA_SSID}\""
        "APP_WIFI_STA_PASSWORD=\"${WIFI_STA_PASSWORD}\""
    )
    target_link_libraries(app PRIVATE
        pico_lwip_http
        pico_lwip_mdns
    )
    if(APP_BOARD_HAS_WIFI)
        # The station / AP on the CYW43439, with the AP's DHCP and DNS.
        add_subdirectory(drivers/ap_servers)
        target_sources(app PRIVATE app/web/front_wifi.c)  # the front unit on Wi-Fi
        target_sources(app PRIVATE app/web/ntp_wifi.c)    # the NTP server on Wi-Fi
        target_link_libraries(app PRIVATE ap_servers pico_cyw43_arch_lwip_threadsafe_background)
        target_compile_definitions(app PRIVATE "CYW43_HOST_NAME=\"opengins\"")
    endif()
    pico_set_lwip_httpd_content(app PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}/app/web/www/index.html
        ${CMAKE_CURRENT_LIST_DIR}/app/web/www/status.html
        ${CMAKE_CURRENT_LIST_DIR}/app/web/www/config.html
        ${CMAKE_CURRENT_LIST_DIR}/app/web/www/calib.html
        ${CMAKE_CURRENT_LIST_DIR}/app/web/www/common.js
        ${CMAKE_CURRENT_LIST_DIR}/app/web/www/common.css)
    endif()
elseif(WEB_MODE STREQUAL "off")
    target_compile_definitions(app PRIVATE APP_WEB_MODE=0)
else()
    message(FATAL_ERROR "WEB_MODE must be always, switch or off, not '${WEB_MODE}'")
endif()

# How the W5500 is driven (plans/pico-variants-and-options.md, "The web page
# over the W5500"). sockets: the chip's own UDP sockets (eth.c, as before).
# lwip: socket 0 in MACRAW as an lwIP netif (eth_netif.c): ARP, ping and,
# on a pico2, the web pages; the UDP channels follow. lwip is the default on
# a pico2 (required there for the pages) and can't yet share lwIP with the
# CYW43's (the Wi-Fi web page on a pico2_w).
if(APP_BOARD_HAS_WIFI OR APP_NET_COPROC)
    set(ETH_STACK_DEFAULT sockets)
else()
    set(ETH_STACK_DEFAULT lwip)
endif()
set(ETH_STACK ${ETH_STACK_DEFAULT} CACHE STRING "W5500 driven as: sockets or lwip")
set_property(CACHE ETH_STACK PROPERTY STRINGS sockets lwip)
if(APP_NET_COPROC AND NOT ETH_STACK STREQUAL "sockets")
    message(FATAL_ERROR "APP_ROLE=main has no lwIP: ETH_STACK must be sockets (the W5500 moves to the coprocessor)")
endif()
if(NOT APP_BOARD_HAS_WIFI AND NOT APP_NET_COPROC AND NOT WEB_MODE STREQUAL "off" AND NOT ETH_STACK STREQUAL "lwip")
    message(FATAL_ERROR "PICO_BOARD=pico2 serves its pages on the W5500 through lwIP: ETH_STACK must be lwip (or WEB_MODE off)")
endif()
if(ETH_STACK STREQUAL "lwip")
    if(APP_BOARD_HAS_WIFI AND NOT WEB_MODE STREQUAL "off")
        message(FATAL_ERROR "ETH_STACK=lwip on a pico2_w needs WEB_MODE=off for now: lwIP on both the W5500 and the CYW43 is not written yet")
    endif()
    target_sources(app PRIVATE app/eth_netif.c)
    target_compile_definitions(app PRIVATE APP_ETH_LWIP=1)
    target_link_libraries(app PRIVATE pico_lwip_nosys)
elseif(ETH_STACK STREQUAL "sockets")
    target_compile_definitions(app PRIVATE APP_ETH_LWIP=0)
else()
    message(FATAL_ERROR "ETH_STACK must be sockets or lwip, not '${ETH_STACK}'")
endif()

# Bluetooth LE to SW Maps on the survey pole (plans/rtcm-over-bluetooth.md):
# the Nordic UART Service through BTstack on the CYW43439, NMEA out and RTCM
# in. Built by default on a pico2_w and started at boot when the pole is the
# platform; impossible on a pico2 (no radio).
if(APP_BOARD_HAS_WIFI OR APP_NET_COPROC)
    set(BLUETOOTH_DEFAULT on)
else()
    set(BLUETOOTH_DEFAULT off)
endif()
set(BLUETOOTH ${BLUETOOTH_DEFAULT} CACHE STRING "Bluetooth LE to SW Maps: on or off")
set_property(CACHE BLUETOOTH PROPERTY STRINGS on off)
if(BLUETOOTH STREQUAL "on" AND APP_NET_COPROC)
    # On the coprocessor; bt_nus.h is app/svc_link.c here.
    target_compile_definitions(app PRIVATE APP_BT_BUILT=1)
elseif(BLUETOOTH STREQUAL "on")
    if(NOT APP_BOARD_HAS_WIFI)
        message(FATAL_ERROR "PICO_BOARD=pico2 has no radio: BLUETOOTH must be off")
    endif()
    target_sources(app PRIVATE app/bt/bt_nus.c)
    target_include_directories(app PRIVATE app/bt) # btstack_config.h
    target_compile_definitions(app PRIVATE APP_BT_BUILT=1
        # BTstack's TLV flash bank: two sectors below the firmware's own
        # records (settings -2, IMU calibration -4, pole mount -6), not the
        # SDK default (the last two, where the settings are).
        "PICO_FLASH_BANK_STORAGE_OFFSET=(PICO_FLASH_SIZE_BYTES - 8u * 4096u)")
    target_link_libraries(app PRIVATE pico_btstack_ble pico_btstack_cyw43)
    if(WEB_MODE STREQUAL "off")
        # No web server: the radio for Bluetooth alone, without lwIP on the
        # CYW43 (CYW43_LWIP=0; still the threadsafe background context).
        target_link_libraries(app PRIVATE pico_cyw43_arch_none)
    endif()
    pico_btstack_make_gatt_header(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/app/bt/opengins.gatt)
elseif(BLUETOOTH STREQUAL "off")
    target_compile_definitions(app PRIVATE APP_BT_BUILT=0)
else()
    message(FATAL_ERROR "BLUETOOTH must be on or off, not '${BLUETOOTH}'")
endif()
# Firmware update over the network (plans/ota-update.md, app/ota.h): the
# flash gets a partition table with two application partitions, A and B
# (link/partition_table.json, installed once over USB as
# partition_table.uf2), and POST /update writes a new UF2 into the one not
# running. The image is flagged try-before-you-buy (TBYB) and hashed, so the
# bootrom refuses a damaged copy and a new image that doesn't reach the main
# loop falls back to the previous one. Such an image only starts through a
# FLASH_UPDATE boot (the BOOTSEL drive, picotool load -x, or the update
# itself), not after an SWD write: build OTA=off for SWD.
if(WEB_MODE STREQUAL "off")
    set(OTA_DEFAULT off)
else()
    set(OTA_DEFAULT on)
endif()
set(OTA ${OTA_DEFAULT} CACHE STRING "Firmware update over the network: on or off")
set_property(CACHE OTA PROPERTY STRINGS on off)
if(OTA STREQUAL "on")
    if(WEB_MODE STREQUAL "off")
        message(FATAL_ERROR "OTA=on needs the web server: with WEB_MODE=off use OTA=off")
    endif()
    target_sources(app PRIVATE app/ota.c)
    if(APP_NET_COPROC)
        target_sources(app PRIVATE app/ota_link.c) # the UF2 through the coprocessor
    endif()
    target_compile_definitions(app PRIVATE APP_OTA=1 PICO_CRT0_IMAGE_TYPE_TBYB=1)
    target_link_libraries(app PRIVATE boot_uf2_headers boot_picobin_headers boot_picoboot_headers)
    pico_hash_binary(app)
    pico_init_picotool()
    set(APP_PT_JSON ${CMAKE_CURRENT_LIST_DIR}/link/partition_table.json)
    set(APP_PT_UF2 ${CMAKE_CURRENT_BINARY_DIR}/partition_table.uf2)
    add_custom_command(OUTPUT ${APP_PT_UF2}
        COMMAND picotool partition create --quiet ${APP_PT_JSON} ${APP_PT_UF2}
        DEPENDS ${APP_PT_JSON}
        COMMENT "Partition table for the network update (partition_table.uf2)")
    add_custom_target(partition_table ALL DEPENDS ${APP_PT_UF2})
elseif(OTA STREQUAL "off")
    target_compile_definitions(app PRIVATE APP_OTA=0)
else()
    message(FATAL_ERROR "OTA must be on or off, not '${OTA}'")
endif()

# The one CYW43439 start shared by Wi-Fi and Bluetooth (app/radio.h).
if(APP_BOARD_HAS_WIFI AND (BLUETOOTH STREQUAL "on" OR NOT WEB_MODE STREQUAL "off"))
    target_sources(app PRIVATE app/radio.c)
endif()

target_link_libraries(app PRIVATE
    pico_stdlib
    pico_multicore
    pico_util
    pico_sync
    pico_flash
    hardware_flash
    hardware_watchdog
    hardware_uart
    hardware_i2c
    hardware_adc
    port
    uart_dma
    bmp581
    ism330dhcx
    tfluna
    inslib
    pulse_in
    flow_io
    sd_card
    pico_rand
    pico_unique_id
)

# Default flash (XIP) binary. A whole-image copy_to_ram build won't fit once
# the CYW43 Wi-Fi firmware and lwIP are linked in, so only the core 1 filter
# path (INSLIB, nav_core1.c and the SDK calls it makes) goes to SRAM, through
# the linker-script override in link/. The timestamping ISRs are marked
# __not_in_flash_func in their drivers. See plans/web-config-server.md,
# "Memory layout", and check with tools/check_ram_path.py.
pico_add_linker_script_override_path(app ${CMAKE_CURRENT_LIST_DIR}/link
    FILES default_text_excludes.incl default_rodata_excludes.incl)

# Core 0's own code at -O2 instead of the Release -O3 (APP_CORE0_OPT). On the
# bench (flow, 2026-12-07; plans/teensy41-aio-port.md, Phase 0) core 0's load
# was 20 % at -O3, about 15.5 % at -O2 and 38 % at -Os, with core 1 unchanged:
# -O2 makes these files 18 % smaller (172 to 141 KB of flash code) and runs
# faster from flash; -Os is smaller still (118 KB) but much slower. The core 1
# filter path stays at -O3 (it runs from SRAM; INSLIB itself is -O2,
# drivers/inslib), and so do the drivers with DMA or timestamping ISRs
# (uart_dma, pulse_in, flow_io, port, bmp581: at -Os bmp581_irq0() called
# gpio_get_irq_event_mask() out of line, from flash, which
# tools/check_ram_path.py caught). The SDK, lwIP, BTstack and CYW43 code keep
# the build type's flags. A source file's options come after the target's on
# the compiler line, so APP_CORE0_OPT wins there.
set(APP_CORE1_SOURCES app/nav_core1.c core/nav_filter.c core/pole_aid.c)
get_target_property(APP_ALL_SOURCES app SOURCES)
foreach(src IN LISTS APP_ALL_SOURCES)
    if(NOT src IN_LIST APP_CORE1_SOURCES AND src MATCHES "^(app|core|port)/")
        list(APPEND APP_CORE0_SOURCES ${src})
    endif()
endforeach()
set(APP_CORE0_OPT -O2 CACHE STRING "Optimisation flag for core 0's own sources: -O2, -O3 or -Os")
set_source_files_properties(${APP_CORE0_SOURCES}
    PROPERTIES COMPILE_OPTIONS ${APP_CORE0_OPT})
target_compile_options(tfluna PRIVATE ${APP_CORE0_OPT})
target_compile_options(ism330dhcx PRIVATE ${APP_CORE0_OPT})
target_compile_options(w5500 PRIVATE ${APP_CORE0_OPT})
target_compile_options(sd_card PRIVATE ${APP_CORE0_OPT})

# Debug output on USB CDC. UART0 is the TM210, so stdio must never use it.
pico_enable_stdio_usb(app 1)
pico_enable_stdio_uart(app 0)

# USB log mode (app/usb_log.h): a larger CDC transmit FIFO than the SDK's 64
# bytes, so the 50-70 kB/s field-test stream leaves in bigger pieces. 4 KB
# also holds the whole 1 Hz status text (about 3.2 KB), which with 2 KB
# waited for the host for up to 1.5 ms.
target_compile_definitions(app PRIVATE CFG_TUD_CDC_TX_BUFSIZE=4096)

# How long printf on USB waits for room before dropping the text: 1 ms instead
# of the SDK's 500 ms. A host that keeps the port open without reading (a
# stopped `cat`, a paused script) otherwise blocked core 0 for 500 ms, longer
# than the 8 KB IMU ring holds (about 146 ms), so the ring overflowed and
# core 1 went without IMU samples. The wait counts from the last time there
# was room, so a stalled host costs 1 ms once, not per call.
target_compile_definitions(app PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000)

# Shared IRQ handler slots: the SDK default (6 with stdio_usb) is used up by
# USB, CYW43 and the GPIO raw handlers (PPS, BMP581 INT, the speed inputs,
# the camera strobe); a hard assert at boot otherwise.
target_compile_definitions(app PRIVATE PICO_MAX_SHARED_IRQ_HANDLERS=12)

pico_add_extra_outputs(app)

# Phase 0 of the network coprocessor (plans/coprocessor-split.md): two bench
# firmwares for the link, built only when asked for by name. On a pico2 the
# main unit's end (ninja link_bench), on a pico2_w the coprocessor
# (ninja coproc). Both use the platform-free core/link (host test
# tools/test_link.c).
add_subdirectory(drivers/link_pio EXCLUDE_FROM_ALL)
if(APP_BOARD_HAS_WIFI)
    add_subdirectory(coproc_pico EXCLUDE_FROM_ALL)
else()
    add_subdirectory(link_bench EXCLUDE_FROM_ALL)
endif()

# The coprocessor's image with the main unit's (APP_ROLE=main): this source
# tree again for the pico2_w in build/coproc, only its coproc target, with
# coproc.uf2 / coproc.elf copied next to app.uf2. Built every time (ninja
# there finds nothing to do when nothing changed).
if(APP_NET_COPROC)
    include(ExternalProject)
    set(COPROC_BIN ${CMAKE_BINARY_DIR}/coproc)
    set(COPROC_TOOL_ARGS)
    foreach(v picotool_DIR pioasm_DIR)
        if(${v})
            list(APPEND COPROC_TOOL_ARGS -D${v}=${${v}})
        endif()
    endforeach()
    ExternalProject_Add(coproc_image
        SOURCE_DIR ${CMAKE_CURRENT_LIST_DIR}
        BINARY_DIR ${COPROC_BIN}
        CMAKE_ARGS
            -DPICO_BOARD=pico2_w -DAPP_ROLE=all
            -DPICO_SDK_PATH=${PICO_SDK_PATH}
            ${COPROC_TOOL_ARGS}
            -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
            "-DWIFI_STA_SSID=${WIFI_STA_SSID}"
            "-DWIFI_STA_PASSWORD=${WIFI_STA_PASSWORD}"
            -DWIFI_MODE=${WIFI_MODE}
        BUILD_COMMAND ${CMAKE_COMMAND} --build ${COPROC_BIN} --target coproc
        INSTALL_COMMAND ${CMAKE_COMMAND} -E copy_if_different
            ${COPROC_BIN}/coproc_pico/coproc.uf2 ${COPROC_BIN}/coproc_pico/coproc.elf ${CMAKE_BINARY_DIR}
        BUILD_ALWAYS ON
        USES_TERMINAL_BUILD ON)
endif()
