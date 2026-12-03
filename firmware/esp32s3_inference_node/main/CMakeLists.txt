set(requires
    inmp441
    mfcc_espdl
    tflm_mfcc_model
    stm32_link
    mqtt_cert
    esp_timer
    esp_wifi
    esp_netif
    esp_event
    nvs_flash
)
# ESP-MQTT is part of ESP-IDF 5.x; from 6.0 it comes from the component
# registry (see idf_component.yml) and is added automatically.
if(IDF_VERSION_MAJOR LESS 6)
    list(APPEND requires mqtt)
endif()

idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES ${requires}
)
