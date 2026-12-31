# YF-80 有刷 H 桥与 CURR ADC 驱动。
idf_component_register(
    SRCS
        "brushed_driver.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_adc
        esp_driver_ledc
    PRIV_REQUIRES
        esp_driver_gpio
        log
        logging
)
