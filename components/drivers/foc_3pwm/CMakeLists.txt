# 三相 3PWM MCPWM 驱动。
idf_component_register(
    SRCS
        "foc_pwm_driver.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_mcpwm
    PRIV_REQUIRES
        contracts
        esp_driver_gpio
        logging
)
