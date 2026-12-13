# Phase 0 bench firmware: the main unit's end of the coprocessor link on a
# plain Pico 2 (plans/coprocessor-split.md). Not built by default:
#   cmake -S firmware -B firmware/build-pico2 -G Ninja -DPICO_BOARD=pico2
#   ninja -C firmware/build-pico2 link_bench
# Output: link_bench.uf2 / link_bench.elf.

set(FW ${CMAKE_CURRENT_LIST_DIR}/..)
# The firmware version file comes from the fw_version target of the parent.
set_source_files_properties(${FW_VERSION_C} PROPERTIES GENERATED TRUE)

add_executable(link_bench EXCLUDE_FROM_ALL
    ${CMAKE_CURRENT_LIST_DIR}/link_bench.c
    ${FW}/app/link_main.c
    ${FW}/core/link/link.c
    ${FW}/core/link/link_cobs.c
    ${FW}/core/link/link_soak.c
    ${FW_VERSION_C}
)
add_dependencies(link_bench fw_version)

target_include_directories(link_bench PRIVATE ${FW}/app ${FW}/core/link)
target_compile_options(link_bench PRIVATE -Wall -Wextra)
target_compile_definitions(link_bench PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000)

target_link_libraries(link_bench PRIVATE pico_stdlib pico_rand port link_pio hardware_i2c hardware_spi)

pico_enable_stdio_usb(link_bench 1)
pico_enable_stdio_uart(link_bench 0)
pico_add_extra_outputs(link_bench)
