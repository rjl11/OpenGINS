# The platform layer of the shared core on the Pico SDK (core/port/port.h):
# port_impl.h and the PPS edge interrupt, with the PPS edge counter every
# platform shares. Drivers and the app link it for port.h.

add_library(port STATIC
    ${CMAKE_CURRENT_LIST_DIR}/port_pps.c
    ${CMAKE_CURRENT_LIST_DIR}/../../core/port/port_pps_common.c
)

target_include_directories(port PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../../core/port
)

target_link_libraries(port PUBLIC hardware_sync hardware_gpio hardware_irq pico_time pico_platform)
