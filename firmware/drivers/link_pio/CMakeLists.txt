# The main unit's PIO UART to the network coprocessor
# (plans/coprocessor-split.md, "The link"), used by app/link_main.c.
#
# Usage from the firmware project, after pico_sdk_init():
#   add_subdirectory(drivers/link_pio)
#   target_link_libraries(<target> PRIVATE link_pio)

add_library(link_pio STATIC ${CMAKE_CURRENT_LIST_DIR}/link_pio.c)

pico_generate_pio_header(link_pio ${CMAKE_CURRENT_LIST_DIR}/link_pio_uart.pio)

target_include_directories(link_pio PUBLIC ${CMAKE_CURRENT_LIST_DIR})

target_link_libraries(link_pio PRIVATE
    hardware_clocks hardware_dma hardware_gpio hardware_pio
)
target_link_libraries(link_pio PUBLIC hardware_pio)
