idf_component_register(
    SRCS "main.c" "synth.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES flow esp_timer esp_mm esp_hw_support esp_psram heap)
