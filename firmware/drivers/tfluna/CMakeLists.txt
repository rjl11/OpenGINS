# TF-Luna lidar rangefinder on I2C (Pico SDK).
#
# Usage from the firmware project, after pico_sdk_init():
#   add_subdirectory(drivers/tfluna)
#   target_link_libraries(app PRIVATE tfluna)

add_library(tfluna STATIC
    ${CMAKE_CURRENT_LIST_DIR}/tfluna.c
)

target_include_directories(tfluna PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(tfluna
    PUBLIC  hardware_i2c
    PRIVATE hardware_gpio hardware_timer
)
