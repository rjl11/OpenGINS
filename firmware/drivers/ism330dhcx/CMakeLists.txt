# ST ISM330DHCX IMU driver (Pico SDK), the roof IMU in place of the TM210
# (plans/imu-ism330dhcx.md). The register table and FIFO decoder are the
# platform-free core/drivers/ism330/ism330_fifo.c, compiled in here.
#
# Usage from the firmware project, after pico_sdk_init():
#   add_subdirectory(drivers/ism330dhcx)
#   target_link_libraries(app PRIVATE ism330dhcx)

set(ISM330_CORE_DIR ${CMAKE_CURRENT_LIST_DIR}/../../core)

add_library(ism330dhcx STATIC
    ${CMAKE_CURRENT_LIST_DIR}/ism330dhcx.c
    ${ISM330_CORE_DIR}/drivers/ism330/ism330_fifo.c
)

target_include_directories(ism330dhcx PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}
    ${ISM330_CORE_DIR}
    ${ISM330_CORE_DIR}/drivers/ism330
)

target_link_libraries(ism330dhcx
    PUBLIC  hardware_i2c
    PRIVATE hardware_dma hardware_gpio pico_time
)
