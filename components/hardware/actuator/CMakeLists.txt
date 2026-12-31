# 三轴实时执行器所有者：双路 FOC 与 M3 YF-80 有刷闭环任务。
idf_component_register(
    SRCS
        "brushed_motor.c"
        "foc_motor.c"
    INCLUDE_DIRS "include"
    REQUIRES
        foc_core
        yf80_brushed
    PRIV_REQUIRES
        as5600
        bsp
        contracts
        esp_timer
        foc_3pwm
        freertos
        logging
        quad_encoder
)
