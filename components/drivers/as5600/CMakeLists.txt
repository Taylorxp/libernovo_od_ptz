# AS5600 磁编码器 I2C 驱动。
idf_component_register(
    SRCS
        "as5600.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_i2c
    PRIV_REQUIRES
        logging
)
