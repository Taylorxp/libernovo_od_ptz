# 180B 正交四倍频编码器 PCNT 驱动。
idf_component_register(
    SRCS
        "brushed_encoder.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES
        esp_driver_gpio
        esp_driver_pcnt
        freertos
        logging
)
