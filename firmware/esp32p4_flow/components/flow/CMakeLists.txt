idf_component_register(
    SRCS "img.c" "flow_sad.c" "flow_lk.c" "par.c" "pie_probe.c"
         "sad_pie.S" "lk_pie.S" "det_pie.S" "pie_probe.S"
    INCLUDE_DIRS "include" "../../../../common"
    PRIV_REQUIRES esp_mm esp_hw_support heap freertos)
