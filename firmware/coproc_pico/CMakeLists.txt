# The network coprocessor on a Pico 2 W (plans/coprocessor-split.md,
# "Coprocessor (Pico 2 W)"): Wi-Fi
# and the pages for a main unit built with APP_ROLE=main (Phase 1), and the
# Phase 0 link soak against firmware/link_bench. Not built by default:
#   cmake -S firmware -B firmware/build -G Ninja        (PICO_BOARD=pico2_w)
#   ninja -C firmware/build coproc
# Output: coproc.uf2 / coproc.elf.

set(FW ${CMAKE_CURRENT_LIST_DIR}/..)
# The firmware version file comes from the fw_version target of the parent.
set_source_files_properties(${FW_VERSION_C} PROPERTIES GENERATED TRUE)

add_executable(coproc EXCLUDE_FROM_ALL
    ${CMAKE_CURRENT_LIST_DIR}/coproc.c
    ${CMAKE_CURRENT_LIST_DIR}/link_co.c
    ${CMAKE_CURRENT_LIST_DIR}/co_web.c
    ${CMAKE_CURRENT_LIST_DIR}/co_svc.c
    ${CMAKE_CURRENT_LIST_DIR}/co_front.c
    ${CMAKE_CURRENT_LIST_DIR}/co_ota.c
    ${FW}/app/net_console.c
    ${FW}/app/ntrip.c
    ${FW}/app/ntrip_view.c
    ${FW}/app/ntrip_net_lwip.c
    ${FW}/app/ntrip_net_w5500.c
    ${FW}/core/dns_query.c
    ${FW}/app/eth.c
    ${FW}/core/aog_pgn.c
    ${FW}/app/bt/bt_nus.c
    ${FW}/core/ntrip_proto.c
    ${FW}/core/rtcm_frame.c
    ${FW}/core/gnss_time.c
    ${FW}/core/ntp_server.c
    ${FW}/app/web/ntp_wifi.c
    ${CMAKE_CURRENT_LIST_DIR}/co_ntp.c
    ${FW}/core/web/jsonw.c
    ${CMAKE_CURRENT_LIST_DIR}/wifi_load.c
    ${FW}/app/web/web.c
    ${FW}/app/radio.c
    ${FW}/port/pico/flash_rec.c
    ${FW}/core/link/link.c
    ${FW}/core/link/link_cobs.c
    ${FW}/core/link/link_blob.c
    ${FW}/core/link/link_soak.c
    ${FW}/core/link/link_time.c
    ${FW_VERSION_C}
)
add_dependencies(coproc fw_version)

# This folder first: its board_pins.h and lwipopts.h (httpd's delayed reads)
# rather than the main firmware's.
target_include_directories(coproc PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${FW}/core/link ${FW}/app
    ${FW}/core ${FW}/app/bt ${FW}/core/drivers/um980 ${FW}/core/drivers/ublox_f9p
    ${FW}/core/drivers/tm210 ${FW}/../common)
target_compile_options(coproc PRIVATE -Wall -Wextra)
target_compile_definitions(coproc PRIVATE
    WEB_COPROC=1
    # The NTRIP client's room is the link credit (co_svc.c), and BTstack's
    # flash bank below the settings cache (as the main firmware places it).
    # The W5500 is on its own sockets (eth.c, ETH_STACK=sockets): NTRIP and
    # the network console use it beside Wi-Fi.
    NTRIP_ROOM_DEFAULT=NULL
    APP_ETH_LWIP=0
    "BOARD_PINS_FILE=<board_pins.h>"
    "PICO_FLASH_BANK_STORAGE_OFFSET=(PICO_FLASH_SIZE_BYTES - 8u * 4096u)"
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000
    PICO_MAX_SHARED_IRQ_HANDLERS=8
    "COPROC_WIFI_SSID=\"${WIFI_STA_SSID}\""
    "COPROC_WIFI_PASSWORD=\"${WIFI_STA_PASSWORD}\""
    "CYW43_HOST_NAME=\"opengins\"")

if(NOT TARGET ap_servers)
    add_subdirectory(${FW}/drivers/ap_servers ${CMAKE_CURRENT_BINARY_DIR}/ap_servers)
endif()
# The vendored servers compile in this directory too: quiet -Wextra here
# as drivers/ap_servers does for the app.
set_source_files_properties(${FW}/drivers/ap_servers/dhcpserver.c
    ${FW}/drivers/ap_servers/dnsserver.c PROPERTIES COMPILE_OPTIONS "-Wno-unused-parameter")
target_link_libraries(coproc PRIVATE pico_stdlib pico_rand pico_flash hardware_flash hardware_dma
    hardware_uart hardware_watchdog uart_dma port ap_servers pico_lwip_http pico_lwip_mdns
    pico_cyw43_arch_lwip_threadsafe_background pico_btstack_ble pico_btstack_cyw43
    w5500 pico_unique_id) # the W5500 on SPI1 (eth.c, board_pins.h)
pico_btstack_make_gatt_header(coproc PRIVATE ${FW}/app/bt/opengins.gatt)

pico_set_lwip_httpd_content(coproc PRIVATE
    ${FW}/app/web/www/index.html
    ${FW}/app/web/www/status.html
    ${FW}/app/web/www/config.html
    ${FW}/app/web/www/calib.html
    ${FW}/app/web/www/common.js
    ${FW}/app/web/www/common.css)

# Its own network update (Phase 4): app/ota.c on POST /update_co, A/B
# partitions with the main firmware's partition table (partition_table.uf2,
# once over USB) and a try-before-you-buy image. POST /update is the main
# unit's UF2, passed on (co_ota.c).
set(COPROC_OTA on CACHE STRING "Coprocessor: its own network update (on or off)")
set_property(CACHE COPROC_OTA PROPERTY STRINGS on off)
if(COPROC_OTA STREQUAL "on")
    target_sources(coproc PRIVATE ${FW}/app/ota.c)
    target_compile_definitions(coproc PRIVATE APP_OTA=1 "OTA_URI=\"/update_co\"" PICO_CRT0_IMAGE_TYPE_TBYB=1)
    target_link_libraries(coproc PRIVATE boot_uf2_headers boot_picobin_headers boot_picoboot_headers)
    pico_hash_binary(coproc)
else()
    target_compile_definitions(coproc PRIVATE APP_OTA=0)
endif()

pico_enable_stdio_usb(coproc 1)
pico_enable_stdio_uart(coproc 0)
pico_add_extra_outputs(coproc)
