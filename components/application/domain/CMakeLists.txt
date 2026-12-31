# 三轴/双轴运动编排域。
idf_component_register(
    SRCS
        "ptz_motion.c"
        "stand_motion.c"
    INCLUDE_DIRS "include"
    REQUIRES
        stand_ble_protocol
    PRIV_REQUIRES
        actuator
        contracts
        esp_timer
        foc_core
        logging
)
