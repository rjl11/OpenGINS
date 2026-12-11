idf_component_register(
    SRCS "cam_main.c" "net.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES flow esp_timer esp_psram heap esp_driver_i2c vfs esp_eth esp_netif esp_event lwip)
