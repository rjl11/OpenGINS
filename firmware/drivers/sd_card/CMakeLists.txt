# microSD card on SPI (sd_spi.c) with ChaN's FatFs (external/fatfs) on top.
# plans/sd-card-logging.md.
#
# Usage from the firmware project, after pico_sdk_init():
#   add_subdirectory(drivers/sd_card)
#   target_link_libraries(app PRIVATE sd_card)
#
# ffconf.h is ours (this folder); external/fatfs holds FatFs without one,
# so ff.h's #include "ffconf.h" finds this copy on the include path.

set(FATFS_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../external/fatfs)

add_library(sd_card STATIC
    ${CMAKE_CURRENT_LIST_DIR}/sd_spi.c
    ${CMAKE_CURRENT_LIST_DIR}/diskio.c
    ${FATFS_DIR}/ff.c
    ${FATFS_DIR}/ffunicode.c
)

target_include_directories(sd_card PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}
    ${FATFS_DIR}
)

target_link_libraries(sd_card
    PUBLIC  hardware_spi
    PRIVATE hardware_dma hardware_gpio pico_time
)
