idf_component_register(
    SRCS "stm32_link.c" "stm32_link_parse.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_uart esp_timer
)
