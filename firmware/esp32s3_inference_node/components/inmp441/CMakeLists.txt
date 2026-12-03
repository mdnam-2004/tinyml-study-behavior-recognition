idf_component_register(
    SRCS "inmp441.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_i2s esp_timer
)
