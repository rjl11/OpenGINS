# u-blox ZED-F9P GNSS receiver driver (Pico SDK): UBX parser, PPS
# time-tagging, the boot-time check/provision state machine and the RTCM
# MSM epoch fix (plans/gnss-ublox-f9p.md).
#
# Usage from the firmware project, after pico_sdk_init():
#   add_subdirectory(drivers/uart_dma)
#   add_subdirectory(drivers/ublox_f9p)
#   target_link_libraries(app PRIVATE ublox_f9p)

add_library(ublox_f9p STATIC
    ${CMAKE_CURRENT_LIST_DIR}/ublox_f9p.c
    ${CMAKE_CURRENT_LIST_DIR}/ubx.c
    ${CMAKE_CURRENT_LIST_DIR}/rtcm_msm.c
)

target_include_directories(ublox_f9p PUBLIC ${CMAKE_CURRENT_LIST_DIR})

target_link_libraries(ublox_f9p
    PUBLIC  uart_dma
    PRIVATE hardware_gpio hardware_irq hardware_sync pico_time pico_stdio
)
