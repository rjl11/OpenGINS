# Wi-Fi iperf test build for the Pico 2 W: an iperf2 TCP server (lwIP's
# lwiperf) and nothing else, to measure the CYW43439 link on its own.
# Separate from the firmware in firmware/ (which has no iperf in it); based on
# pico-examples' pico_w/wifi/iperf. Usage in README.md next to this file.
#
#   cmake -S firmware/tools/wifi_iperf -B firmware/tools/wifi_iperf/build -G Ninja
#   ninja -C firmware/tools/wifi_iperf/build
# Output: build/wifi_iperf.uf2 (and .elf for SWD).

cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2_w CACHE STRING "Board (needs a CYW43: pico2_w)")
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(WIFI_SSID "MyWiFi" CACHE STRING "Station network to join")
set(WIFI_PASSWORD "" CACHE STRING "Its password; empty for an open network")
# The firmware's lwipopts.h uses 4 (TCP_WND and TCP_SND_BUF = 4 x MSS);
# pico-examples use 8. Build both to see what the window costs.
set(IPERF_WND_MSS 8 CACHE STRING "TCP_WND and TCP_SND_BUF in units of TCP_MSS")
# ON: 266 MHz with the CYW43 PIO SPI divider 3, as firmware/CMakeLists.txt
# sets it; OFF: the SDK's 150 MHz and divider 2 (as pico-examples).
option(IPERF_CLK_266 "Run at the firmware's 266 MHz clock" ON)
# Empty: the Pico is the iperf server (the host sends). An IPv4 address: the
# Pico is the client and sends a 10 s test to that host's `iperf -s` every
# 15 s (iperf 2.1+ can't run -r / -d against lwiperf's server).
set(IPERF_CLIENT_IP "" CACHE STRING "Host to send to (client mode), empty for server mode")

include(${CMAKE_CURRENT_LIST_DIR}/../../pico_sdk_import.cmake)
project(wifi_iperf C CXX ASM)
set(CMAKE_C_STANDARD 11)

if(IPERF_CLK_266)
    add_compile_definitions(
        SYS_CLK_MHZ=266
        PLL_SYS_VCO_FREQ_HZ=1596000000
        PLL_SYS_POSTDIV1=6
        PLL_SYS_POSTDIV2=1
        SYS_CLK_VREG_VOLTAGE_AUTO_ADJUST=1
        SYS_CLK_VREG_VOLTAGE_MIN=VREG_VOLTAGE_1_20
        CYW43_PIO_CLOCK_DIV_INT=3
    )
endif()

pico_sdk_init()

add_executable(wifi_iperf main.c)
target_compile_definitions(wifi_iperf PRIVATE
    "WIFI_SSID=\"${WIFI_SSID}\""
    "WIFI_PASSWORD=\"${WIFI_PASSWORD}\""
    IPERF_WND_MSS=${IPERF_WND_MSS}
    "CYW43_HOST_NAME=\"opengins-iperf\""
)
if(NOT IPERF_CLIENT_IP STREQUAL "")
    target_compile_definitions(wifi_iperf PRIVATE "IPERF_CLIENT_IP=\"${IPERF_CLIENT_IP}\"")
endif()
target_include_directories(wifi_iperf PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(wifi_iperf
    pico_stdlib
    pico_cyw43_arch_lwip_threadsafe_background
    pico_lwip_iperf
)
pico_enable_stdio_usb(wifi_iperf 1)
pico_enable_stdio_uart(wifi_iperf 0)
pico_add_extra_outputs(wifi_iperf)
